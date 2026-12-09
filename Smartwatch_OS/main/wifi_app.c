// File: Smartwatch_OS/main/wifi_app.c
#include "wifi_app.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif_sntp.h"
#include "esp_mac.h"
#include "esp_http_server.h"
#include "esp_eap_client.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs.h"
#include "low_power.h"

static const char *TAG = "WiFi_App";

static bool s_is_ap_mode = false;
static bool s_is_connected = false;
static bool s_wifi_initialized = false;
static bool s_wifi_enabled = false;          // OFF at boot: the user switches it on in Settings (saved in NVS)
static int s_reboot_timer = -1;
static volatile bool s_radio_claimed = false;
static bool s_radio_was_off = false;
static httpd_handle_t server = NULL;

// --- join progress, reported to the phone app ---
static wifi_link_state_t s_link_state = WIFI_LINK_IDLE;
static char s_link_why[40] = "";
static uint8_t s_fail_count = 0;
static wifi_app_event_cb_t s_ev_cb = NULL;
static esp_timer_handle_t s_retry_timer = NULL;
static volatile bool s_deep_ps = false;      // screen off + idle
static volatile bool s_xfer_ps = false;      // transfer running

static wifi_ps_type_t wanted_ps(void) {
    if (s_xfer_ps) return WIFI_PS_NONE;
    return (s_deep_ps || power_saving_enabled()) ? WIFI_PS_MAX_MODEM : WIFI_PS_MIN_MODEM;
}
void wifi_app_apply_ps(void) {
    if (s_wifi_initialized && s_wifi_enabled && !s_radio_claimed) esp_wifi_set_ps(wanted_ps());
}
void wifi_app_set_deep_sleep(bool deep) {
    s_deep_ps = deep;
    wifi_app_apply_ps();
}
void wifi_app_set_transfer(bool on) {
    s_xfer_ps = on;
    wifi_app_apply_ps();
}

// Saved Wi-Fi on/off choice. Default OFF (battery): the radio is not even started at boot.
static bool load_wifi_pref(void) {
    nvs_handle_t h; uint8_t v = 0;
    if (nvs_open("smartwatch", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "wifi_en", &v); nvs_close(h); }
    return v != 0;
}
static void save_wifi_pref(bool on) {
    nvs_handle_t h;
    if (nvs_open("smartwatch", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "wifi_en", on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

#define NVS_NAMESPACE "smartwatch"
#define NVS_KEY_IDENTITY "wifi_ent_id"
#define NVS_KEY_TZ "wifi_tz"

bool get_wifi_connected_status(void) { return s_is_connected; }
int get_reboot_timer(void) { return s_reboot_timer; }
void decrement_reboot_timer(void) { if (s_reboot_timer > 0) s_reboot_timer--; }

bool is_wifi_initialized(void) {
    return s_wifi_initialized;
}

static void save_tz_env(const char *tz_env) {
    nvs_handle_t my_handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &my_handle) == ESP_OK) {
        nvs_set_str(my_handle, NVS_KEY_TZ, tz_env);
        nvs_commit(my_handle);
        nvs_close(my_handle);
    }
}

static void save_ent_identity(const char *identity) {
    nvs_handle_t my_handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &my_handle) == ESP_OK) {
        nvs_set_str(my_handle, NVS_KEY_IDENTITY, identity);
        nvs_commit(my_handle);
        nvs_close(my_handle);
    }
}

static void load_ent_identity(char *identity, size_t max_len) {
    nvs_handle_t my_handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &my_handle) == ESP_OK) {
        size_t required_size = max_len;
        nvs_get_str(my_handle, "wifi_ent_id", identity, &required_size);
        nvs_close(my_handle);
    } else {
        identity[0] = '\0';
    }
}

static void url_decode(char *dst, const char *src) {
    char a, b;
    while (*src) {
        if ((*src == '%') && ((a = src[1]) && (b = src[2])) && (isxdigit((unsigned char)a) && isxdigit((unsigned char)b))) {
            if (a >= 'a') a -= 'a' - 'A'; else if (a >= 'A') a -= ('A' - 10); else a -= '0';
            if (b >= 'a') b -= 'a' - 'A'; else if (b >= 'A') b -= ('A' - 10); else b -= '0';
            *dst++ = 16 * a + b; src += 3;
        } else if (*src == '+') {
            *dst++ = ' '; src++;
        } else {
            *dst++ = *src++;
        }
    }
    *dst = '\0';
}

static void scan_networks(void) {
    ESP_LOGI(TAG, "Initiating network scan...");
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(100));
    wifi_scan_config_t scan_config = { .scan_type = WIFI_SCAN_TYPE_ACTIVE };
    esp_wifi_scan_start(&scan_config, true);
}

static esp_err_t http_get_handler(httpd_req_t *req) {
    scan_networks();

    httpd_resp_send_chunk(req, "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width, initial-scale=1.0'>", -1);
    httpd_resp_send_chunk(req, "<style>body{background:#111;color:#fff;font-family:sans-serif;padding:20px;text-align:center;} select,input[type=text],input[type=password]{box-sizing:border-box;width:100%;padding:10px;margin:10px 0;border-radius:5px;background:#222;color:#fff;border:1px solid #444;} label{font-weight:bold;font-size:14px;}</style></head><body>", -1);
    httpd_resp_send_chunk(req, "<h2>Smartwatch Setup</h2><form action='/save' method='POST' onsubmit='saveToLocal(); document.getElementById(\"time\").value=Math.floor(Date.now()/1000); document.getElementById(\"tz_offset\").value=new Date().getTimezoneOffset();' style='display:inline-block;text-align:left;width:100%;max-width:300px;'>", -1);
    httpd_resp_send_chunk(req, "<label>Select Network:</label><br><select name='ssid' id='ssid' style='width:100%;padding:10px;margin:10px 0;border-radius:5px;background:#222;color:#fff;border:1px solid #444;'>", -1);

    uint16_t ap_count = 0;
    esp_wifi_scan_get_ap_num(&ap_count);
    if (ap_count > 0) {
        wifi_ap_record_t *ap_records = malloc(sizeof(wifi_ap_record_t) * ap_count);
        if (ap_records != NULL && esp_wifi_scan_get_ap_records(&ap_count, ap_records) == ESP_OK) {
            for (int i = 0; i < ap_count; i++) {
                if (strlen((char *)ap_records[i].ssid) == 0) continue;
                char opt[128];
                snprintf(opt, sizeof(opt), "<option value=\"%s\">%s</option>", (char *)ap_records[i].ssid, (char *)ap_records[i].ssid);
                httpd_resp_send_chunk(req, opt, -1);
            }
        }
        free(ap_records);
    } else {
        httpd_resp_send_chunk(req, "<option value=''>No networks found...</option>", -1);
    }

    httpd_resp_send_chunk(req, "</select><br>", -1);
    httpd_resp_send_chunk(req, "<label>Identity / Username (Enterprise Wi-Fi):</label><br><input type='text' name='identity' id='identity' placeholder='Optional (e.g. school username)'><br>", -1);
    httpd_resp_send_chunk(req, "<label>Password:</label><br><input type='password' id='pass' name='pass'><br>", -1);
    httpd_resp_send_chunk(req, "<div style='margin-bottom:15px;'><input type='checkbox' id='show_pass' onclick='togglePass()'> <label for='show_pass' style='font-size:12px;color:#aaa;'>Show Password</label></div>", -1);
    httpd_resp_send_chunk(req, "<input type='hidden' id='time' name='time' value=''>", -1);
    httpd_resp_send_chunk(req, "<input type='hidden' id='tz_offset' name='tz_offset' value=''>", -1);
    httpd_resp_send_chunk(req, "<input type='submit' value='Save & Connect' style='width:100%;padding:15px;margin-top:10px;background:#00bfff;color:#000;border:none;border-radius:5px;font-weight:bold;font-size:16px;cursor:pointer;'>", -1);
    httpd_resp_send_chunk(req, "</form><script>function togglePass(){var x=document.getElementById(\"pass\"); if(x.type===\"password\"){x.type=\"text\";}else{x.type=\"password\";}} function saveToLocal(){localStorage.setItem(\"ssid\", document.getElementById(\"ssid\").value); localStorage.setItem(\"identity\", document.getElementById(\"identity\").value); localStorage.setItem(\"pass\", document.getElementById(\"pass\").value);}</script></body></html>", -1);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t http_post_handler(httpd_req_t *req) {
    char buf[512];
    int ret = httpd_req_recv(req, buf, req->content_len);
    if (ret <= 0) return ESP_FAIL;
    buf[ret] = '\0';

    char ssid[64] = {0}, pass[64] = {0}, identity[64] = {0}, time_str[32] = {0}, tz_str[32] = {0};
    char *pair = strtok(buf, "&");
    while (pair != NULL) {
        char *eq = strchr(pair, '=');
        if (eq) {
            *eq = '\0';
            char decoded_val[64] = {0};
            url_decode(decoded_val, eq + 1);
            if (strcmp(pair, "ssid") == 0) strncpy(ssid, decoded_val, sizeof(ssid) - 1);
            else if (strcmp(pair, "pass") == 0) strncpy(pass, decoded_val, sizeof(pass) - 1);
            else if (strcmp(pair, "identity") == 0) strncpy(identity, decoded_val, sizeof(identity) - 1);
            else if (strcmp(pair, "time") == 0) strncpy(time_str, decoded_val, sizeof(time_str) - 1);
            else if (strcmp(pair, "tz_offset") == 0) strncpy(tz_str, decoded_val, sizeof(tz_str) - 1);
        }
        pair = strtok(NULL, "&");
    }

    long timestamp = atol(time_str);
    long tz_offset = atol(tz_str);
    if (timestamp > 1000000000) {
        wifi_app_set_time(timestamp, tz_offset);
    }

    wifi_config_t wifi_config = {0};
    strncpy((char *)wifi_config.sta.ssid, ssid, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char *)wifi_config.sta.password, pass, sizeof(wifi_config.sta.password) - 1);
    esp_wifi_set_storage(WIFI_STORAGE_FLASH);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    save_ent_identity(identity);
    save_wifi_pref(true);          // the user just set up a network: keep Wi-Fi on after the reboot

    httpd_resp_sendstr(req, "<!DOCTYPE html><html><body style='background:#111;color:#fff;text-align:center;padding-top:50px;'><h2 style='color:#00bfff;'>Saved! Rebooting...</h2></body></html>");
    s_reboot_timer = 3;
    return ESP_OK;
}

static void sntp_sync_notification_cb(struct timeval *tv) {
    (void)tv;
    ESP_LOGI(TAG, "SNTP synchronized successfully. Syncing time to hardware PCF85063 RTC.");
    sync_external_rtc_time();
}

void wifi_app_set_event_cb(wifi_app_event_cb_t cb) { s_ev_cb = cb; }

static void emit_link(wifi_link_state_t st, const char *why) {
    s_link_state = st;
    snprintf(s_link_why, sizeof(s_link_why), "%s", why ? why : "");
    if (s_ev_cb) s_ev_cb();
}

wifi_link_state_t wifi_app_link_state(void) {
    if (s_is_ap_mode) return WIFI_LINK_AP;
    if (!s_wifi_enabled) return WIFI_LINK_OFF;
    if (s_is_connected) return WIFI_LINK_CONNECTED;
    if (s_link_state == WIFI_LINK_CONNECTED) return WIFI_LINK_CONNECTING;  // dropped, retrying
    return s_link_state;
}

const char *wifi_app_link_state_str(void) {
    switch (wifi_app_link_state()) {
    case WIFI_LINK_OFF: return "off";
    case WIFI_LINK_IDLE: return "idle";
    case WIFI_LINK_CONNECTING: return "connecting";
    case WIFI_LINK_CONNECTED: return "ok";
    case WIFI_LINK_FAILED: return "failed";
    case WIFI_LINK_AP: return "ap";
    }
    return "off";
}

const char *wifi_app_fail_reason(void) { return s_link_why; }

int wifi_app_rssi(void) {
    wifi_ap_record_t rec;
    if (s_is_connected && esp_wifi_sta_get_ap_info(&rec) == ESP_OK) return rec.rssi;
    return 0;
}

static const char *reason_text(uint8_t r) {
    switch (r) {
    case WIFI_REASON_NO_AP_FOUND: return "Network not found (2.4 GHz only)";
    case WIFI_REASON_AUTH_FAIL:
    case WIFI_REASON_AUTH_EXPIRE:
    case WIFI_REASON_MIC_FAILURE:
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT: return "Wrong password";
    case WIFI_REASON_802_1X_AUTH_FAILED: return "Work/school login failed";
    case WIFI_REASON_ASSOC_FAIL: return "Router refused the watch";
    case WIFI_REASON_BEACON_TIMEOUT: return "Signal lost";
    default: return "Could not join";
    }
}

static void retry_timer_cb(void *arg) {
    (void)arg;
    if (!s_is_connected && !s_is_ap_mode && s_wifi_enabled && !s_radio_claimed) esp_wifi_connect();
}

static void schedule_retry(void) {
    if (!s_retry_timer) {
        esp_timer_create_args_t a = { .callback = retry_timer_cb, .name = "wifi_retry" };
        if (esp_timer_create(&a, &s_retry_timer) != ESP_OK) { s_retry_timer = NULL; return; }
    }
    esp_timer_stop(s_retry_timer);
    // Every try is a full-band scan (~100+ mA for a second or two), so back off: 20 s, 40 s, 80 s ... max 5 min
    // (never less than 2 min while the screen is off). A watch away from its router would otherwise scan forever.
    uint32_t sec = 20;
    for (int i = 6; i < s_fail_count && sec < 300; i++) sec *= 2;
    if (sec > 300) sec = 300;
    if (s_deep_ps && sec < 120) sec = 120;
    esp_timer_start_once(s_retry_timer, (uint64_t)sec * 1000000ULL);
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        char identity[64] = {0};
        load_ent_identity(identity, sizeof(identity));
        if (strlen(identity) > 0) {
            wifi_config_t sta_config;
            esp_wifi_get_config(WIFI_IF_STA, &sta_config);
            esp_wifi_sta_enterprise_enable();
            esp_eap_client_set_identity((uint8_t *)identity, strlen(identity));
            esp_eap_client_set_username((uint8_t *)identity, strlen(identity));
            esp_eap_client_set_password((uint8_t *)sta_config.sta.password, strlen((char *)sta_config.sta.password));
        } else {
            esp_wifi_sta_enterprise_disable();
        }
        if (!s_is_ap_mode && s_wifi_enabled && !s_radio_claimed) {
            wifi_config_t conf;
            if (esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK && strlen((char *)conf.sta.ssid) > 0) {
                ESP_LOGI(TAG, "Connecting to saved network: %s...", (char *)conf.sta.ssid);
                s_fail_count = 0;
                emit_link(WIFI_LINK_CONNECTING, "");
                esp_wifi_connect();
            } else {
                ESP_LOGW(TAG, "No Wi-Fi credentials saved in NVS yet.");
                emit_link(WIFI_LINK_IDLE, "");
            }
        }
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *d = (const wifi_event_sta_disconnected_t *)event_data;
        uint8_t reason = d ? d->reason : 0;
        s_is_connected = false;
        if (!s_is_ap_mode && s_wifi_enabled && !s_radio_claimed) {
            wifi_config_t conf;
            if (esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK && strlen((char *)conf.sta.ssid) > 0) {
                if (reason == WIFI_REASON_ASSOC_LEAVE) {
                    // we asked for this (new credentials / scan): start a fresh attempt
                    s_fail_count = 0;
                    emit_link(WIFI_LINK_CONNECTING, "");
                    esp_wifi_connect();
                } else {
                    if (s_fail_count < 250) s_fail_count++;
                    ESP_LOGW(TAG, "Wi-Fi disconnected, reason %d (%s), attempt %d", reason, reason_text(reason), s_fail_count);
                    if (s_fail_count == 3) emit_link(WIFI_LINK_FAILED, reason_text(reason));   // tell the phone once
                    else if (s_fail_count < 3 && s_link_state == WIFI_LINK_CONNECTED) emit_link(WIFI_LINK_CONNECTING, "");
                    if (s_fail_count < 6) esp_wifi_connect();
                    else schedule_retry();
                }
            }
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        s_is_connected = true;
        s_fail_count = 0;
        emit_link(WIFI_LINK_CONNECTED, "");
        esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
        config.sync_cb = sntp_sync_notification_cb;
        esp_netif_sntp_init(&config);
    }
}

void init_wifi(void) {
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_wifi_set_storage(WIFI_STORAGE_FLASH);

    wifi_config_t stored_config;
    if (esp_wifi_get_config(WIFI_IF_STA, &stored_config) == ESP_OK) {
        ESP_LOGI(TAG, "Stored SSID in NVS on boot: '%s'", (char *)stored_config.sta.ssid);
    }

    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);
    esp_wifi_set_mode(WIFI_MODE_STA);
    s_wifi_initialized = true;
    s_wifi_enabled = load_wifi_pref();
    if (s_wifi_enabled) {
        esp_wifi_start();                       // STA_START event connects to the saved network
        esp_wifi_set_ps(wanted_ps());
    } else {
        ESP_LOGI(TAG, "Wi-Fi is OFF (enable it in Settings). The driver is ready for ESP-NOW apps.");
    }
}

static void ap_task_runner(void *arg) {
    (void)arg;
    s_is_ap_mode = true;
    s_wifi_enabled = true;           // the hotspot is a running radio (not saved: a reboot returns to the saved choice)
    esp_wifi_stop();
    esp_wifi_set_mode(WIFI_MODE_APSTA);
    wifi_config_t ap_config = {
        .ap = { .ssid = "Smartwatch_AP", .ssid_len = 13, .channel = 1, .password = "12345678", .max_connection = 4, .authmode = WIFI_AUTH_WPA2_PSK }
    };
    esp_wifi_set_config(WIFI_IF_AP, &ap_config);
    esp_wifi_start();
    vTaskDelay(pdMS_TO_TICKS(500));
    scan_networks();

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t uri_get = { .uri = "/", .method = HTTP_GET, .handler = http_get_handler };
        httpd_register_uri_handler(server, &uri_get);
        httpd_uri_t uri_post = { .uri = "/save", .method = HTTP_POST, .handler = http_post_handler };
        httpd_register_uri_handler(server, &uri_post);
    }
    vTaskDelete(NULL);
}

void start_ap_mode_task(void) {
    xTaskCreate(ap_task_runner, "ap_task", 4096, NULL, 5, NULL);
}

bool is_wifi_enabled(void) {
    return s_wifi_enabled;
}

void toggle_wifi(void) {
    if (s_radio_claimed || s_is_ap_mode) {
        ESP_LOGW(TAG, "toggle_wifi ignored: radio in use by an app / hotspot");
        return;
    }
    if (s_wifi_enabled) {
        esp_err_t err = esp_wifi_stop();
        if (err == ESP_OK) {
            s_wifi_enabled = false;
            s_is_connected = false;
            if (s_retry_timer) esp_timer_stop(s_retry_timer);
            save_wifi_pref(false);
            ESP_LOGI(TAG, "Wi-Fi Transceiver Disabled Successfully");
        } else {
            ESP_LOGE(TAG, "Failed to disable Wi-Fi: %d", err);
        }
    } else {
        esp_err_t err = esp_wifi_start();
        if (err == ESP_OK) {
            s_wifi_enabled = true;
            save_wifi_pref(true);
            esp_wifi_set_ps(wanted_ps());
            ESP_LOGI(TAG, "Wi-Fi Transceiver Enabled Successfully");
        } else {
            ESP_LOGE(TAG, "Failed to enable Wi-Fi: %d", err);
        }
    }
}

esp_err_t wifi_app_radio_acquire(uint8_t channel) {
    if (!s_wifi_initialized) {
        ESP_LOGE(TAG, "radio_acquire: Wi-Fi not initialised");
        return ESP_ERR_INVALID_STATE;
    }
    s_radio_claimed = true;

    s_radio_was_off = !s_wifi_enabled;
    if (s_radio_was_off) {
        esp_err_t e = esp_wifi_start();
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "radio_acquire: esp_wifi_start: %s", esp_err_to_name(e));
            s_radio_claimed = false;
            return e;
        }
    }

    esp_wifi_disconnect();
    s_is_connected = false;

    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 5; i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
        err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
        if (err == ESP_OK) break;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "radio_acquire: set_channel(%d): %s", channel, esp_err_to_name(err));
        wifi_app_radio_release();
        return err;
    }
    esp_wifi_set_ps(WIFI_PS_NONE);

    uint8_t pri = 0; wifi_second_chan_t sec;
    esp_wifi_get_channel(&pri, &sec);
    ESP_LOGI(TAG, "radio acquired for camera, channel %d", pri);
    return ESP_OK;
}

void wifi_app_radio_release(void) {
    if (!s_radio_claimed) return;
    s_radio_claimed = false;
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_ps(wanted_ps());
    if (s_radio_was_off) {
        esp_wifi_stop();
        s_radio_was_off = false;
        ESP_LOGI(TAG, "radio released (Wi-Fi stays off)");
        return;
    }
    wifi_config_t conf;
    if (!s_is_ap_mode && esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK && strlen((char *)conf.sta.ssid) > 0) {
        esp_wifi_connect();
    }
    ESP_LOGI(TAG, "radio released");
}

void wifi_app_link_info(char *ssid, size_t ssid_max, char *ip, size_t ip_max, const char **mode) {
    ssid[0] = '\0'; ip[0] = '\0';
    *mode = s_is_ap_mode ? "ap" : (s_wifi_enabled ? "sta" : "off");
    if (s_is_ap_mode) { snprintf(ip, ip_max, "192.168.4.1"); snprintf(ssid, ssid_max, "Smartwatch_AP"); return; }
    if (!s_is_connected) return;
    wifi_ap_record_t rec;
    if (esp_wifi_sta_get_ap_info(&rec) == ESP_OK) snprintf(ssid, ssid_max, "%s", (char *)rec.ssid);
    esp_netif_t *nif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t info;
    if (nif && esp_netif_get_ip_info(nif, &info) == ESP_OK) snprintf(ip, ip_max, IPSTR, IP2STR(&info.ip));
}

bool wifi_app_set_time(long epoch, long tz_min) {
    if (epoch < 1000000000) return false;
    char tz_env_str[32];
    long abs_min = labs(tz_min);
    snprintf(tz_env_str, sizeof(tz_env_str), "GMT%s%ld:%02ld",
             (tz_min < 0) ? "-" : "", abs_min / 60, abs_min % 60);
    setenv("TZ", tz_env_str, 1);
    tzset();
    save_tz_env(tz_env_str);
    struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    sync_external_rtc_time();
    ESP_LOGI(TAG, "Time synced from phone link: %ld, TZ: %s", epoch, tz_env_str);
    return true;
}

static void restart_task(void *arg) { (void)arg; vTaskDelay(pdMS_TO_TICKS(1500)); esp_restart(); }

bool wifi_app_set_credentials(const char *ssid, const char *pass, const char *identity) {
    if (!ssid || !ssid[0] || strlen(ssid) > 32 || (pass && strlen(pass) > 63)) return false;
    wifi_config_t wc = {0};
    strncpy((char *)wc.sta.ssid, ssid, sizeof(wc.sta.ssid) - 1);
    if (pass) strncpy((char *)wc.sta.password, pass, sizeof(wc.sta.password) - 1);
    esp_wifi_set_storage(WIFI_STORAGE_FLASH);
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    save_ent_identity(identity ? identity : "");
    ESP_LOGI(TAG, "Wi-Fi credentials saved from phone link: %s", ssid);
    s_fail_count = 0;
    if (s_retry_timer) esp_timer_stop(s_retry_timer);
    s_is_connected = false;
    emit_link(WIFI_LINK_CONNECTING, "");   // so the phone never shows the previous network as "connected"

    bool enterprise = identity && identity[0];
    if (!s_radio_claimed) save_wifi_pref(true);     // sending a network from the phone = the user wants Wi-Fi on
    if (enterprise || s_is_ap_mode) {
        xTaskCreate(restart_task, "pl_restart", 2048, NULL, 5, NULL);
    } else if (!s_radio_claimed) {
        if (!s_wifi_enabled) {
            if (esp_wifi_start() == ESP_OK) { s_wifi_enabled = true; esp_wifi_set_ps(wanted_ps()); }
        } else {
            esp_wifi_sta_enterprise_disable();
            esp_wifi_disconnect();
        }
    } else {
        emit_link(WIFI_LINK_FAILED, "Camera is using the radio");
    }
    return true;
}

esp_err_t wifi_app_scan_networks(wifi_scan_entry_t *out, int max_out, int *out_count) {
    if (!out || max_out <= 0 || !out_count) return ESP_ERR_INVALID_ARG;
    *out_count = 0;
    if (!s_wifi_initialized || s_radio_claimed) return ESP_ERR_INVALID_STATE;

    bool temp_start = false;
    if (!s_wifi_enabled) {
        if (esp_wifi_start() != ESP_OK) return ESP_FAIL;
        temp_start = true;
        vTaskDelay(pdMS_TO_TICKS(150));
    } else if (!s_is_connected && !s_is_ap_mode) {
        esp_wifi_disconnect();
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    wifi_scan_config_t scan_cfg = { .scan_type = WIFI_SCAN_TYPE_ACTIVE };
    esp_err_t err = esp_wifi_scan_start(&scan_cfg, true);
    if (err == ESP_OK) {
        uint16_t ap_num = 0;
        esp_wifi_scan_get_ap_num(&ap_num);
        if (ap_num > 0) {
            if (ap_num > 48) ap_num = 48;
            wifi_ap_record_t *recs = calloc(ap_num, sizeof(wifi_ap_record_t));
            if (recs) {
                if (esp_wifi_scan_get_ap_records(&ap_num, recs) == ESP_OK) {
                    int cnt = 0;
                    for (uint16_t i = 0; i < ap_num; i++) {
                        const char *ssid = (const char *)recs[i].ssid;
                        if (!ssid[0]) continue;
                        int existing = -1;
                        for (int j = 0; j < cnt; j++) {
                            if (strcmp(out[j].ssid, ssid) == 0) { existing = j; break; }
                        }
                        if (existing >= 0) {
                            if (recs[i].rssi > out[existing].rssi) {
                                out[existing].rssi = recs[i].rssi;
                                out[existing].channel = recs[i].primary;
                                out[existing].secure = (recs[i].authmode != WIFI_AUTH_OPEN);
                            }
                        } else if (cnt < max_out) {
                            memset(&out[cnt], 0, sizeof(out[cnt]));
                            strncpy(out[cnt].ssid, ssid, sizeof(out[cnt].ssid) - 1);
                            out[cnt].rssi = recs[i].rssi;
                            out[cnt].channel = recs[i].primary;
                            out[cnt].secure = (recs[i].authmode != WIFI_AUTH_OPEN);
                            cnt++;
                        }
                    }
                    for (int i = 0; i < cnt - 1; i++) {
                        for (int j = i + 1; j < cnt; j++) {
                            if (out[j].rssi > out[i].rssi) {
                                wifi_scan_entry_t tmp = out[i];
                                out[i] = out[j];
                                out[j] = tmp;
                            }
                        }
                    }
                    *out_count = cnt;
                }
                free(recs);
            }
        }
    }

    if (temp_start) {
        esp_wifi_stop();
    } else if (!s_is_connected && !s_is_ap_mode && s_wifi_enabled) {
        wifi_config_t conf;
        if (esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK && strlen((char *)conf.sta.ssid) > 0) {
            esp_wifi_connect();
        }
    }
    return err;
}