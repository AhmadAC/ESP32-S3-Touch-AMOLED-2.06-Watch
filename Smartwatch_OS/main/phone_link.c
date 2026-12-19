// File: Smartwatch_OS/main/phone_link.c
#include "phone_link.h"
#include "phone_link_sd.h"
#include "wifi_app.h"
#include "battery.h"
#include "sd_card.h"
#include "ui_app.h"
#include "display_brightness.h"
#include "ancs_client.h"
#include "ancs_proto.h"
#include "beeper.h"
#include "hardware_button.h"
#include "volume.h"
#include "alarms.h"
#include "low_power.h"
#include "notify_dbg.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <math.h>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "cJSON.h"

#if defined(CONFIG_BT_NIMBLE_ENABLED) && defined(CONFIG_BT_NIMBLE_ROLE_PERIPHERAL)
#define PL_HAVE_BLE 1
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
extern void ble_store_config_init(void);
#endif

static const char *TAG = "PHONE_LINK";

#define HTTP_PORT   8080
#define NVS_NS      "smartwatch"
#define NVS_KEY     "link_key"

static char s_key[17];

static volatile bool s_bt_want = false;      // Bluetooth switched on (Settings)
static volatile bool s_bt_busy = false;      // a switch is in progress

static bool load_bt_pref(void) {
    nvs_handle_t h; uint8_t v = 1;                // default: ON (nothing saved yet); a saved choice overrides it
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "bt_en", &v); nvs_close(h); }
    return v != 0;
}
static void save_bt_pref(bool on) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) { nvs_set_u8(h, "bt_en", on ? 1 : 0); nvs_commit(h); nvs_close(h); }
}

// Bluetooth battery saver ("ble_eco", default ON): slow connection interval while idle, slow advertising when nobody is connected.
static volatile int s_eco = -1;                          // -1 = not read from NVS yet
bool phone_link_eco_enabled(void) {
    if (s_eco < 0) {
        nvs_handle_t h; uint8_t v = 1;
        if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "ble_eco", &v); nvs_close(h); }
        s_eco = v ? 1 : 0;
    }
    return s_eco == 1;
}
static void conn_retune(void);                           // re-evaluate connection parameters / advertising after a change
void phone_link_eco_set(bool on) {
    s_eco = on ? 1 : 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) { nvs_set_u8(h, "ble_eco", on ? 1 : 0); nvs_commit(h); nvs_close(h); }
    ESP_LOGI(TAG, "Bluetooth battery saver %s", on ? "ON" : "OFF");
    conn_retune();
}

// The battery saver (slow connection, slow advertising) only applies while the watch's Power saving switch is ON.
// With Power saving OFF the user wants full responsiveness: fast connection interval, no skipped events.
static bool eco_active(void) { return phone_link_eco_enabled() && power_saving_enabled(); }

static void load_or_create_key(void) {
    nvs_handle_t h;
    size_t n = sizeof(s_key);
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) { snprintf(s_key, sizeof(s_key), "0000000000000000"); return; }
    if (nvs_get_str(h, NVS_KEY, s_key, &n) != ESP_OK || strlen(s_key) != 16) {
        uint8_t r[8]; esp_fill_random(r, sizeof(r));
        for (int i = 0; i < 8; i++) snprintf(s_key + i * 2, 3, "%02x", r[i]);
        nvs_set_str(h, NVS_KEY, s_key);
        nvs_commit(h);
    }
    nvs_close(h);
}

static void add_ctl_fields(cJSON *j) {
    cJSON_AddBoolToObject(j, "scr", is_screen_on);                     // watch screen on
    cJSON_AddStringToObject(j, "app", ui_current_app());               // home clock settings camera files ap recorder hand car servo notify dog app
    cJSON_AddNumberToObject(j, "vol", volume_get());
    cJSON_AddBoolToObject(j, "mute", volume_is_muted());
    cJSON_AddBoolToObject(j, "ps", power_saving_enabled());            // power saving (low-power mode when idle)
    cJSON_AddNumberToObject(j, "to", ui_screen_timeout_get());         // screen-off time-out, seconds (0 = never)
    cJSON_AddBoolToObject(j, "wen", is_wifi_enabled());                // Wi-Fi radio switched on
    cJSON_AddBoolToObject(j, "bo", beeper_overlay_enabled());          // "Beeping screen" switch
    cJSON_AddBoolToObject(j, "eco", phone_link_eco_enabled());         // Bluetooth battery saver
}

// full = false: the compact set that goes into BLE notifications (must stay under the ATT MTU, iOS gives ~180 bytes).
static int build_status(char *out, size_t max, bool with_key, bool full) {
    char ssid[33] = "", ip[16] = "";
    const char *mode = "off";
    wifi_app_link_info(ssid, sizeof(ssid), ip, sizeof(ip), &mode);
    int bat = battery_percent_shown();            // same number as the watch screens
    bool chg = axp2101_is_charging();

    cJSON *j = cJSON_CreateObject();
    cJSON_AddNumberToObject(j, "bat", bat);
    cJSON_AddBoolToObject(j, "chg", chg);
    cJSON_AddStringToObject(j, "mode", mode);
    cJSON_AddStringToObject(j, "ssid", ssid);
    cJSON_AddStringToObject(j, "ip", ip);
    cJSON_AddStringToObject(j, "wifi", wifi_app_link_state_str());   // off idle connecting ok failed ap
    cJSON_AddBoolToObject(j, "sd", sd_card_is_mounted());
    cJSON_AddNumberToObject(j, "br", brightness_get());                // screen brightness, percent
    cJSON_AddBoolToObject(j, "beep", beeper_active());                 // find-my-watch alarm is sounding
    cJSON_AddBoolToObject(j, "chg_scr", charge_screen_enabled());      // charging screen switch
    if (full) add_ctl_fields(j);
    if (with_key) cJSON_AddStringToObject(j, "key", s_key);
    char *s = cJSON_PrintUnformatted(j);
    int n = s ? snprintf(out, max, "%s", s) : 0;
    free(s); cJSON_Delete(j);
    return n;
}

static void ble_notify_status(void);
static void ble_adv_pause(bool pause);
static void pl_fast(uint32_t ms);          // phone is active: use the fast BLE connection interval for ms

// --- activity tracking: drives low-power gating, Wi-Fi power save and the idle hotspot shutdown ---
static volatile uint32_t s_act_ms = 0;
static volatile int s_xfer = 0;
static uint32_t pl_now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static void pl_touch(void) { s_act_ms = pl_now_ms(); }
bool phone_link_busy(void) { return s_xfer > 0 || (uint32_t)(pl_now_ms() - s_act_ms) < 4000; }

// Big transfer: Wi-Fi power save off, and (if no phone is connected over BLE) stop advertising while it runs.
// Advertising shares the one 2.4 GHz radio with Wi-Fi and noticeably slows an HTTP upload.
static void pl_xfer_begin(void) {
    pl_touch();
    if (s_xfer++ == 0) { wifi_app_set_transfer(true); ble_adv_pause(true); }
}
static void pl_xfer_end(void) {
    pl_touch();
    if (s_xfer > 0 && --s_xfer == 0) { wifi_app_set_transfer(false); ble_adv_pause(false); }
}

static void ble_send_dat(const uint8_t *data, size_t len);

static void ble_send_dat_line(const char *tag, const char *op, bool ok, const char *msg) {
    cJSON *j = cJSON_CreateObject();
    cJSON_AddStringToObject(j, "op", op);
    if (msg) cJSON_AddStringToObject(j, "msg", msg);
    char *s = cJSON_PrintUnformatted(j);
    cJSON_Delete(j);
    if (!s) return;
    char line[192];
    int n = snprintf(line, sizeof(line), "%s:%s\n", ok ? tag : "ERR", s);
    free(s);
    if (n > 0) ble_send_dat((const uint8_t *)line, (size_t)n);
}

static void wifi_scan_ble_task(void *arg) {
    (void)arg;
    wifi_scan_entry_t *nets = calloc(20, sizeof(wifi_scan_entry_t));
    int count = 0;
    if (!nets || wifi_app_scan_networks(nets, 20, &count) != ESP_OK) {
        ble_send_dat_line("ERR", "wifi_scan", false, "Scan failed");
        free(nets);
        vTaskDelete(NULL);
        return;
    }
    for (int i = 0; i < count; i++) {
        cJSON *item = cJSON_CreateObject();
        cJSON_AddStringToObject(item, "ssid", nets[i].ssid);
        cJSON_AddNumberToObject(item, "rssi", nets[i].rssi);
        cJSON_AddNumberToObject(item, "ch", nets[i].channel);
        cJSON_AddBoolToObject(item, "sec", nets[i].secure);
        char *s = cJSON_PrintUnformatted(item);
        cJSON_Delete(item);
        if (s) {
            char line[160];
            int n = snprintf(line, sizeof(line), "WSCAN:%s\n", s);
            free(s);
            if (n > 0) ble_send_dat((const uint8_t *)line, (size_t)n);
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }
    free(nets);
    const char *end = "WSCANEND:{}\n";
    ble_send_dat((const uint8_t *)end, strlen(end));
    vTaskDelete(NULL);
}

// Re-reads /sdcard/CLOCK.JSN on the watch. Runs off the NimBLE host task: it reads the SD card and waits for the display lock.
static void clock_reload_ble_task(void *arg) {
    (void)arg;
    char m[96];
    bool ok = ui_reload_clock_style(m, sizeof(m));
    ble_send_dat_line("OK", "clock_reload", ok, m[0] ? m : NULL);
    vTaskDelete(NULL);
}

// ---------------------------------------------------------------- remote control worker
// Screen / app / volume / Wi-Fi commands touch LVGL, NVS and the radio: they must not run on the NimBLE host task or the HTTP task.
// They are queued here and executed by one small task, which also pushes the watch state ("CTL:{...}") to the phone afterwards.
typedef enum { CTL_PUSH, CTL_SCREEN, CTL_APP, CTL_BACK, CTL_VOLUME, CTL_MUTE, CTL_WIFI, CTL_TIMEOUT, CTL_PSAVE, CTL_REBOOT, CTL_TK } ctl_op_t;
typedef struct { uint8_t op; int32_t arg; char name[12]; } ctl_msg_t;
static QueueHandle_t s_ctl_q = NULL;

static bool ctl_post(ctl_op_t op, int32_t arg, const char *name) {
    if (!s_ctl_q) return false;
    ctl_msg_t m; memset(&m, 0, sizeof(m));
    m.op = (uint8_t)op; m.arg = arg;
    if (name) snprintf(m.name, sizeof(m.name), "%s", name);
    return xQueueSend(s_ctl_q, &m, 0) == pdTRUE;
}

static void send_ctl_line(void) {
    cJSON *j = cJSON_CreateObject();
    if (!j) return;
    add_ctl_fields(j);
    char *s = cJSON_PrintUnformatted(j);
    cJSON_Delete(j);
    if (!s) return;
    char line[200];
    int n = snprintf(line, sizeof(line), "CTL:%s\n", s);
    free(s);
    if (n > 0 && n < (int)sizeof(line)) ble_send_dat((const uint8_t *)line, (size_t)n);
}

// ---- alarms + stopwatch -> phone. BLE: TKBEGIN, AL x n, LAP x m, TKEND (each line fits one notification). HTTP: GET /api/timekeep.
static void tk_send_tag(const char *tag, cJSON *j) {
    char *s = cJSON_PrintUnformatted(j);
    cJSON_Delete(j);
    if (!s) return;
    char line[160];
    int n = snprintf(line, sizeof(line), "%s:%s\n", tag, s);
    free(s);
    if (n > 0 && n < (int)sizeof(line)) ble_send_dat((const uint8_t *)line, (size_t)n);
}

static cJSON *tk_alarm_json(const alarm_t *a) {
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "i", a->id);
    cJSON_AddNumberToObject(o, "h", a->hour);
    cJSON_AddNumberToObject(o, "m", a->min);
    cJSON_AddNumberToObject(o, "d", a->days);          // bit0 = Sunday ... bit6 = Saturday, 0 = once
    cJSON_AddBoolToObject(o, "e", a->enabled);
    cJSON_AddStringToObject(o, "l", a->label);
    return o;
}

static void send_tk_lines(void) {
    tk_send_tag("TKBEGIN", cJSON_CreateObject());
    alarm_t a;
    for (int i = 0; alarms_get_at(i, &a); i++) tk_send_tag("AL", tk_alarm_json(&a));
    int nl = sw_lap_count();
    for (int i = 0; i < nl; i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "n", i + 1);
        cJSON_AddNumberToObject(o, "t", sw_lap_total_ms(i));
        tk_send_tag("LAP", o);
    }
    cJSON *e = cJSON_CreateObject();
    cJSON_AddBoolToObject(e, "run", sw_running());
    cJSON_AddNumberToObject(e, "ms", sw_elapsed_ms());
    cJSON_AddBoolToObject(e, "ring", alarm_ringing());
    tk_send_tag("TKEND", e);
}

void phone_link_tk_changed(void) { ctl_post(CTL_TK, 0, NULL); }

static void ctl_task(void *arg) {
    (void)arg;
    ctl_msg_t m;
    int64_t push_at = 0;                                   // µs; 0 = nothing to push
    bool tk_pending = false;                               // alarms / stopwatch changed: send TKBEGIN..TKEND with the next push
    for (;;) {
        TickType_t wait = portMAX_DELAY;
        if (push_at) {
            int64_t left = push_at - esp_timer_get_time();
            wait = left <= 0 ? 0 : pdMS_TO_TICKS((left + 999) / 1000);
        }
        if (xQueueReceive(s_ctl_q, &m, wait) == pdTRUE) {
            switch ((ctl_op_t)m.op) {
            case CTL_SCREEN:
                screen_set_on(m.arg != 0);
                if (m.arg) ui_user_activity();
                break;
            case CTL_APP:
                if (!is_screen_on) screen_set_on(true);    // wakes the panel and leaves low-power mode
                if (!ui_remote_open(m.name)) {
                    char e[48]; snprintf(e, sizeof(e), "Cannot open %s", m.name);
                    ble_send_dat_line("ERR", "app", false, e);
                }
                ui_user_activity();
                break;
            case CTL_BACK:
                if (!is_screen_on) screen_set_on(true);
                else ui_remote_back();
                ui_user_activity();
                break;
            case CTL_VOLUME:
                volume_set((int)m.arg);
                ui_notify_volume_changed();
                break;
            case CTL_MUTE:
                if (volume_is_muted() != (m.arg != 0)) volume_toggle_mute();
                ui_notify_volume_changed();
                break;
            case CTL_WIFI:
                if (is_wifi_enabled() != (m.arg != 0)) toggle_wifi();
                ui_settings_refresh();
                break;
            case CTL_TIMEOUT:
                ui_screen_timeout_set((int)m.arg);
                break;
            case CTL_PSAVE:
                power_saving_set(m.arg != 0);
                phone_link_power_changed();
                ui_settings_refresh();
                break;
            case CTL_REBOOT:
                vTaskDelay(pdMS_TO_TICKS(400));
                esp_restart();
                break;
            case CTL_TK:
                tk_pending = true;
                break;
            case CTL_PUSH:
            default:
                break;
            }
            push_at = esp_timer_get_time() + 200 * 1000;   // coalesce bursts: one state push 200 ms after the last change
        } else if (push_at) {
            push_at = 0;
            ble_notify_status();
            send_ctl_line();
            if (tk_pending) { tk_pending = false; send_tk_lines(); }
        }
    }
}

// Anything on the watch that the phone shows changed (screen, app, beep, ...). Safe to call from any task, including LVGL.
void phone_link_status_changed(void) {
    if (!ctl_post(CTL_PUSH, 0, NULL)) ble_notify_status();
}

static bool json_flag(const cJSON *j, const char *key, bool *out) {
    const cJSON *v = cJSON_GetObjectItem(j, key);
    if (cJSON_IsBool(v))   { *out = cJSON_IsTrue(v); return true; }
    if (cJSON_IsNumber(v)) { *out = v->valuedouble != 0; return true; }
    return false;
}

static bool exec_command(const char *buf, size_t len, bool from_ble) {
    cJSON *j = cJSON_ParseWithLength(buf, len);
    if (!j) { ESP_LOGW(TAG, "bad json"); return false; }
    bool ok = false;
    const cJSON *c = cJSON_GetObjectItem(j, "cmd");
    if (cJSON_IsString(c)) {
        const char *cmd = c->valuestring;
        if (!strcmp(cmd, "time")) {
            const cJSON *e = cJSON_GetObjectItem(j, "epoch"), *z = cJSON_GetObjectItem(j, "tz");
            ok = cJSON_IsNumber(e) && wifi_app_set_time((long)e->valuedouble, cJSON_IsNumber(z) ? (long)z->valuedouble : 0);
            if (ok) alarms_reschedule();                        // the clock (and maybe the time zone) moved: re-arm the alarm timer
        } else if (!strcmp(cmd, "wifi")) {
            const cJSON *s = cJSON_GetObjectItem(j, "ssid"), *p = cJSON_GetObjectItem(j, "pass"), *i = cJSON_GetObjectItem(j, "identity");
            ok = cJSON_IsString(s) && s->valuestring[0] &&
                 wifi_app_set_credentials(s->valuestring, cJSON_IsString(p) ? p->valuestring : "", cJSON_IsString(i) ? i->valuestring : "");
        } else if (!strcmp(cmd, "ap")) {
            start_ap_mode_task();
            ok = true;
        } else if (!strcmp(cmd, "wf_clear")) {
            ok = pl_sd_clear_watchface();
            if (from_ble) ble_send_dat_line("OK", "wf_clear", ok, ok ? NULL : "SD not mounted");
        } else if (!strcmp(cmd, "brightness")) {
            // {"cmd":"brightness","value":0-255}  (what the phone app sends)  or  {"cmd":"brightness","percent":5-100}
            const cJSON *pv = cJSON_GetObjectItem(j, "percent"), *rv = cJSON_GetObjectItem(j, "value");
            int pct = -1;
            if (cJSON_IsNumber(pv)) pct = (int)lround(pv->valuedouble);
            else if (cJSON_IsNumber(rv)) pct = (int)lround(rv->valuedouble * 100.0 / 255.0);
            ok = (pct >= 0) && brightness_set(pct, true);
            if (!ok && from_ble) ble_send_dat_line("ERR", "brightness", false, brightness_supported() ? "Brightness not applied" : "Brightness not supported by this firmware build");
        } else if (!strcmp(cmd, "beep")) {
            // {"cmd":"beep","seconds":30}  find-my-watch alarm (default 30 s, max 120 s); {"cmd":"beep_stop"} silences it
            const cJSON *sv = cJSON_GetObjectItem(j, "seconds");
            ok = beeper_start(cJSON_IsNumber(sv) && sv->valuedouble > 0 ? (uint32_t)sv->valuedouble : 0);
            if (!ok && from_ble) ble_send_dat_line("ERR", "beep", false, "Speaker busy");
        } else if (!strcmp(cmd, "beep_stop")) {
            beeper_stop();
            ok = true;
        } else if (!strcmp(cmd, "beep_screen")) {
            // {"cmd":"beep_screen","on":true|false}: show (default) or skip the red "Beeping..." screen while the watch beeps
            bool on;
            if (json_flag(j, "on", &on)) { beeper_overlay_set(on); ui_settings_refresh(); ok = true; }   // refresh: the watch's Settings switch follows
        } else if (!strcmp(cmd, "screen")) {
            // {"cmd":"screen","on":true|false}: watch display on / off (same as the POWER button)
            bool on;
            if (json_flag(j, "on", &on)) ok = ctl_post(CTL_SCREEN, on ? 1 : 0, NULL);
        } else if (!strcmp(cmd, "app")) {
            // {"cmd":"app","name":"camera"}: open a screen / app (wakes the display). Names: home clock settings camera files
            // recorder hand car servo notify dog. "home" closes whatever is open.
            const cJSON *n = cJSON_GetObjectItem(j, "name");
            if (cJSON_IsString(n) && n->valuestring[0] && strlen(n->valuestring) < 12) ok = ctl_post(CTL_APP, 0, n->valuestring);
        } else if (!strcmp(cmd, "home")) {
            ok = ctl_post(CTL_APP, 0, "home");
        } else if (!strcmp(cmd, "back")) {
            ok = ctl_post(CTL_BACK, 0, NULL);
        } else if (!strcmp(cmd, "volume")) {
            const cJSON *v = cJSON_GetObjectItem(j, "value");   // 0-100 %
            if (cJSON_IsNumber(v)) ok = ctl_post(CTL_VOLUME, (int32_t)lround(v->valuedouble), NULL);
        } else if (!strcmp(cmd, "mute")) {
            bool on;
            if (json_flag(j, "on", &on)) ok = ctl_post(CTL_MUTE, on ? 1 : 0, NULL);
        } else if (!strcmp(cmd, "wifi_power")) {
            // Wi-Fi radio on / off (the same switch as Settings on the watch). Credentials stay "wifi".
            bool on;
            if (json_flag(j, "on", &on)) ok = ctl_post(CTL_WIFI, on ? 1 : 0, NULL);
        } else if (!strcmp(cmd, "power_save")) {
            bool on;
            if (json_flag(j, "on", &on)) ok = ctl_post(CTL_PSAVE, on ? 1 : 0, NULL);
        } else if (!strcmp(cmd, "screen_timeout")) {
            const cJSON *v = cJSON_GetObjectItem(j, "seconds");  // 15 30 60 300 0 (never)
            if (cJSON_IsNumber(v)) ok = ctl_post(CTL_TIMEOUT, (int32_t)v->valuedouble, NULL);
        } else if (!strcmp(cmd, "ble_eco")) {
            bool on;
            if (json_flag(j, "on", &on)) { phone_link_eco_set(on); ok = true; }
        } else if (!strcmp(cmd, "tk_get")) {
            ok = ctl_post(CTL_TK, 0, NULL);
        } else if (!strcmp(cmd, "alarm_set")) {
            // {"cmd":"alarm_set","id":3 (omit = new),"h":7,"m":30,"d":62 (bit0 Sun..bit6 Sat, 0 = once),"e":true,"l":"Work"}
            const cJSON *id = cJSON_GetObjectItem(j, "id"), *h = cJSON_GetObjectItem(j, "h"), *m = cJSON_GetObjectItem(j, "m");
            const cJSON *d = cJSON_GetObjectItem(j, "d"), *l = cJSON_GetObjectItem(j, "l");
            alarm_t a; memset(&a, 0, sizeof(a));
            a.enabled = true;
            bool en;
            if (json_flag(j, "e", &en)) a.enabled = en;
            if (cJSON_IsNumber(id)) alarms_get((uint8_t)id->valuedouble, &a);        // start from the stored alarm when editing
            if (cJSON_IsNumber(id)) a.id = (uint8_t)id->valuedouble;
            if (json_flag(j, "e", &en)) a.enabled = en;
            if (cJSON_IsNumber(h) && h->valuedouble >= 0 && h->valuedouble < 24) a.hour = (uint8_t)h->valuedouble;
            if (cJSON_IsNumber(m) && m->valuedouble >= 0 && m->valuedouble < 60) a.min = (uint8_t)m->valuedouble;
            if (cJSON_IsNumber(d)) a.days = (uint8_t)((int)d->valuedouble & 0x7F);
            if (cJSON_IsString(l)) snprintf(a.label, sizeof(a.label), "%s", l->valuestring);
            alarm_t cur;
            if (cJSON_IsNumber(id) && alarms_get(a.id, &cur)) ok = alarms_update(&a);
            else ok = alarms_add(&a) > 0;
            if (!ok && from_ble) ble_send_dat_line("ERR", "alarm_set", false, "Alarm list full");
        } else if (!strcmp(cmd, "alarm_del")) {
            const cJSON *id = cJSON_GetObjectItem(j, "id");
            if (cJSON_IsNumber(id)) ok = alarms_remove((uint8_t)id->valuedouble);
        } else if (!strcmp(cmd, "alarm_en")) {
            const cJSON *id = cJSON_GetObjectItem(j, "id");
            bool on;
            if (cJSON_IsNumber(id) && json_flag(j, "on", &on)) ok = alarms_set_enabled((uint8_t)id->valuedouble, on);
        } else if (!strcmp(cmd, "alarm_test")) {
            ok = alarm_test();
        } else if (!strcmp(cmd, "alarm_stop")) {
            alarm_stop(); ok = true;
        } else if (!strcmp(cmd, "alarm_snooze")) {
            alarm_snooze(); ok = true;
        } else if (!strcmp(cmd, "sw")) {
            // {"cmd":"sw","op":"start|stop|toggle|reset|lap|lap_clear"}
            const cJSON *op = cJSON_GetObjectItem(j, "op");
            if (cJSON_IsString(op)) {
                const char *o = op->valuestring;
                ok = true;
                if      (!strcmp(o, "start"))     sw_start();
                else if (!strcmp(o, "stop"))      sw_stop();
                else if (!strcmp(o, "toggle"))    { if (sw_running()) sw_stop(); else sw_start(); }
                else if (!strcmp(o, "reset"))     sw_reset();
                else if (!strcmp(o, "lap"))       ok = sw_lap();
                else if (!strcmp(o, "lap_clear")) sw_laps_clear();
                else ok = false;
            }
        } else if (!strcmp(cmd, "reboot")) {
            ok = ctl_post(CTL_REBOOT, 0, NULL);
        } else if (!strcmp(cmd, "charge_screen")) {
            // {"cmd":"charge_screen","on":true|false}: show the charge arc when the screen is "off" on a charger (default on)
            const cJSON *on = cJSON_GetObjectItem(j, "on");
            if (cJSON_IsBool(on) || cJSON_IsNumber(on)) {
                charge_screen_set(cJSON_IsBool(on) ? cJSON_IsTrue(on) : on->valuedouble != 0);
                ok = true;
            }
        } else if (!strcmp(cmd, "clock_reload")) {
            if (from_ble) {
                ok = (xTaskCreate(clock_reload_ble_task, "pl_clock", 6144, NULL, 4, NULL) == pdPASS);
                if (!ok) ble_send_dat_line("ERR", "clock_reload", false, "Busy");
            } else {
                char m[96];
                ok = ui_reload_clock_style(m, sizeof(m));
            }
        } else if (from_ble && !strcmp(cmd, "wifi_scan")) {
            ok = (xTaskCreate(wifi_scan_ble_task, "pl_wscan", 4096, NULL, 4, NULL) == pdPASS);
            if (!ok) ble_send_dat_line("ERR", "wifi_scan", false, "Busy");
        } else if (from_ble && !strcmp(cmd, "sd_ls")) {
            const cJSON *p = cJSON_GetObjectItem(j, "path");
            const cJSON *sq = cJSON_GetObjectItem(j, "seq");
            const char *path = cJSON_IsString(p) ? p->valuestring : SD_MOUNT_POINT;
            uint32_t seq = cJSON_IsNumber(sq) ? (uint32_t)sq->valuedouble : 0;
            if (pl_sd_valid_path(path)) { pl_sd_ble_list_async(path, seq, ble_send_dat); ok = true; }
            else ble_send_dat_line("ERR", "sd_ls", false, "Invalid path");
        } else if (from_ble && !strcmp(cmd, "sd_get")) {
            const cJSON *p = cJSON_GetObjectItem(j, "path");
            if (cJSON_IsString(p) && pl_sd_valid_path(p->valuestring)) {
                pl_sd_ble_get_async(p->valuestring, ble_send_dat);
                ok = true;
            } else {
                ble_send_dat_line("ERR", "sd_get", false, "Invalid path");
            }
        } else if (from_ble && !strcmp(cmd, "sd_get_abort")) {
            pl_sd_ble_get_abort();
            ok = true;
        } else if (from_ble && !strcmp(cmd, "sd_put_start")) {
            const cJSON *p = cJSON_GetObjectItem(j, "path"), *sz = cJSON_GetObjectItem(j, "size"), *wf = cJSON_GetObjectItem(j, "wf");
            ok = cJSON_IsString(p) && pl_sd_up_begin(p->valuestring, cJSON_IsNumber(sz) ? (uint32_t)sz->valuedouble : 0, cJSON_IsBool(wf) && cJSON_IsTrue(wf));
            ble_send_dat_line("OK", "sd_put_start", ok, ok ? NULL : "Cannot open SD file (use 8.3 name)");
        } else if (from_ble && !strcmp(cmd, "sd_put_end")) {
            ok = pl_sd_up_finish();
            ble_send_dat_line("OK", "sd_put_end", ok, ok ? NULL : "Commit failed");
        } else if (from_ble && !strcmp(cmd, "sd_put_abort")) {
            pl_sd_up_abort();
            ok = true;
        } else if (from_ble && !strcmp(cmd, "sd_rm")) {
            const cJSON *p = cJSON_GetObjectItem(j, "path");
            if (cJSON_IsString(p) && pl_sd_valid_path(p->valuestring)) {
                pl_sd_ble_rm_async(p->valuestring, ble_send_dat);
                ok = true;
            } else {
                ble_send_dat_line("ERR", "sd_rm", false, "Invalid path");
            }
        } else if (from_ble && !strcmp(cmd, "sd_mkdir")) {
            const cJSON *p = cJSON_GetObjectItem(j, "path");
            ok = cJSON_IsString(p) && pl_sd_mkdir(p->valuestring);
            ble_send_dat_line("OK", "sd_mkdir", ok, ok ? NULL : "mkdir failed");
        } else if (from_ble && !strcmp(cmd, "sd_mv")) {
            const cJSON *f = cJSON_GetObjectItem(j, "from"), *t = cJSON_GetObjectItem(j, "to");
            if (cJSON_IsString(f) && cJSON_IsString(t)) {
                bool is_wf = pl_sd_is_watchface_path(f->valuestring) || pl_sd_is_watchface_path(t->valuestring);
                ok = pl_sd_mv(f->valuestring, t->valuestring);
                if (ok && is_wf) ui_reload_watchface();
            }
            ble_send_dat_line("OK", "sd_mv", ok, ok ? NULL : "Rename failed");
        }
    }
    cJSON_Delete(j);
    ESP_LOGI(TAG, "command %s", ok ? "ok" : "rejected");
    return ok;
}

// ---------------------------------------------------------------- HTTP API
static httpd_handle_t s_http;

static void cors(httpd_req_t *r) {
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Headers", "Content-Type, X-Link-Key");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS");
    httpd_resp_set_hdr(r, "Access-Control-Max-Age", "600");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
}

static bool authorised(httpd_req_t *r) {
    pl_touch();
    char k[24] = {0};
    return httpd_req_get_hdr_value_str(r, "X-Link-Key", k, sizeof(k)) == ESP_OK && strcmp(k, s_key) == 0;
}

static bool http_get_query_param(httpd_req_t *r, const char *key, char *out, size_t max) {
    size_t qlen = httpd_req_get_url_query_len(r) + 1;
    if (qlen <= 1 || qlen > 600) return false;
    char *q = malloc(qlen);
    if (!q) return false;
    bool ok = false;
    if (httpd_req_get_url_query_str(r, q, qlen) == ESP_OK) {
        char raw[384];
        if (httpd_query_key_value(q, key, raw, sizeof(raw)) == ESP_OK) {
            pl_url_decode(out, raw, max);
            ok = true;
        }
    }
    free(q);
    return ok;
}

static esp_err_t read_json_body(httpd_req_t *r, char *buf, size_t max) {
    if (r->content_len == 0 || r->content_len >= max) return ESP_ERR_INVALID_SIZE;
    size_t got = 0;
    while (got < r->content_len) {
        int n = httpd_req_recv(r, buf + got, r->content_len - got);
        if (n <= 0) return ESP_FAIL;
        got += (size_t)n;
    }
    buf[got] = '\0';
    return ESP_OK;
}

static esp_err_t h_options(httpd_req_t *r) {
    cors(r);
    httpd_resp_set_status(r, "204 No Content");
    return httpd_resp_send(r, NULL, 0);
}

static esp_err_t h_status(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    char out[512];
    build_status(out, sizeof(out), false, true);
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_sendstr(r, out);
}

static esp_err_t h_timekeep(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    cJSON *j = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(j, "alarms");
    alarm_t a;
    for (int i = 0; alarms_get_at(i, &a); i++) cJSON_AddItemToArray(arr, tk_alarm_json(&a));
    cJSON *laps = cJSON_AddArrayToObject(j, "laps");
    for (int i = 0; i < sw_lap_count(); i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "n", i + 1);
        cJSON_AddNumberToObject(o, "t", sw_lap_total_ms(i));
        cJSON_AddItemToArray(laps, o);
    }
    cJSON_AddBoolToObject(j, "run", sw_running());
    cJSON_AddNumberToObject(j, "ms", sw_elapsed_ms());
    cJSON_AddBoolToObject(j, "ring", alarm_ringing());
    char *s = cJSON_PrintUnformatted(j);
    cJSON_Delete(j);
    if (!s) return httpd_resp_send_500(r);
    httpd_resp_set_type(r, "application/json");
    esp_err_t rc = httpd_resp_sendstr(r, s);
    free(s);
    return rc;
}

static esp_err_t h_cmd(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    char buf[385];
    if (read_json_body(r, buf, sizeof(buf)) != ESP_OK) {
        httpd_resp_set_status(r, "400 Bad Request");
        return httpd_resp_sendstr(r, "{\"error\":\"size\"}");
    }
    httpd_resp_set_type(r, "application/json");
    bool ok = exec_command(buf, strlen(buf), false);
    if (!ok) httpd_resp_set_status(r, "400 Bad Request");
    return httpd_resp_sendstr(r, ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

static esp_err_t h_wifi_scan(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    wifi_scan_entry_t *nets = calloc(20, sizeof(wifi_scan_entry_t));
    int count = 0;
    if (!nets || wifi_app_scan_networks(nets, 20, &count) != ESP_OK) {
        free(nets);
        httpd_resp_set_status(r, "500 Internal Server Error");
        httpd_resp_set_type(r, "application/json");
        return httpd_resp_sendstr(r, "{\"ok\":false,\"nets\":[]}");
    }
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", true);
    cJSON *arr = cJSON_AddArrayToObject(root, "nets");
    for (int i = 0; i < count; i++) {
        cJSON *it = cJSON_CreateObject();
        cJSON_AddStringToObject(it, "ssid", nets[i].ssid);
        cJSON_AddNumberToObject(it, "rssi", nets[i].rssi);
        cJSON_AddNumberToObject(it, "ch", nets[i].channel);
        cJSON_AddBoolToObject(it, "sec", nets[i].secure);
        cJSON_AddItemToArray(arr, it);
    }
    free(nets);
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(r, "application/json");
    esp_err_t err = httpd_resp_sendstr(r, json ? json : "{\"ok\":false}");
    free(json);
    return err;
}

static esp_err_t h_sd_ls(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    char path[256] = SD_MOUNT_POINT;
    http_get_query_param(r, "path", path, sizeof(path));
    if (!pl_sd_valid_path(path)) {
        httpd_resp_set_status(r, "400 Bad Request");
        return httpd_resp_sendstr(r, "{\"ok\":false,\"error\":\"path\"}");
    }
    if (!sd_card_is_mounted() && !sd_card_mount()) {
        httpd_resp_set_type(r, "application/json");
        return httpd_resp_sendstr(r, "{\"ok\":false,\"mounted\":false,\"items\":[]}");
    }
    DIR *d = opendir(path);
    if (!d) {
        httpd_resp_set_status(r, "404 Not Found");
        return httpd_resp_sendstr(r, "{\"ok\":false,\"mounted\":true,\"error\":\"open\"}");
    }
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", true);
    cJSON_AddBoolToObject(root, "mounted", true);
    cJSON_AddStringToObject(root, "path", path);
    cJSON *arr = cJSON_AddArrayToObject(root, "items");
    int count = 0;
    struct dirent *e;
    while ((e = readdir(d)) != NULL && count < 200) {
        if (strcmp(e->d_name, ".") == 0 || strcmp(e->d_name, "..") == 0) continue;
        if (strcasecmp(e->d_name, "PL_TMP.TMP") == 0) continue;
        char full[512];
        if (strlen(path) + 1 + strlen(e->d_name) >= sizeof(full)) continue;
        snprintf(full, sizeof(full), "%s/%s", path, e->d_name);
        struct stat st;
        bool is_dir = (e->d_type == DT_DIR);
        uint32_t sz = 0;
        if (stat(full, &st) == 0) {
            is_dir = S_ISDIR(st.st_mode);
            sz = is_dir ? 0 : (uint32_t)st.st_size;
        }
        cJSON *it = cJSON_CreateObject();
        cJSON_AddStringToObject(it, "name", e->d_name);
        cJSON_AddBoolToObject(it, "dir", is_dir);
        cJSON_AddNumberToObject(it, "size", sz);
        cJSON_AddItemToArray(arr, it);
        count++;
    }
    closedir(d);
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(r, "application/json");
    esp_err_t err = httpd_resp_sendstr(r, json ? json : "{\"ok\":false}");
    free(json);
    return err;
}

static esp_err_t h_sd_get_file_inner(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    char path[256] = {0};
    if (!http_get_query_param(r, "path", path, sizeof(path)) || !pl_sd_valid_path(path)) {
        httpd_resp_set_status(r, "400 Bad Request");
        return httpd_resp_sendstr(r, "{\"error\":\"path\"}");
    }
    if (!sd_card_is_mounted() && !sd_card_mount()) {
        httpd_resp_set_status(r, "503 Service Unavailable");
        return httpd_resp_sendstr(r, "{\"error\":\"sd\"}");
    }
    FILE *f = fopen(path, "rb");
    if (!f) { httpd_resp_set_status(r, "404 Not Found"); return httpd_resp_sendstr(r, "{\"error\":\"not_found\"}"); }
    httpd_resp_set_type(r, "application/octet-stream");
    size_t csz = 16384;
    char *chunk = heap_caps_malloc(csz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!chunk) { csz = 8192; chunk = heap_caps_malloc(csz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); }
    if (!chunk) { csz = 4096; chunk = malloc(csz); }
    if (!chunk) { fclose(f); return httpd_resp_send_500(r); }
    size_t n, total = 0;
    int64_t t0 = esp_timer_get_time();
    esp_err_t err = ESP_OK;
    while ((n = fread(chunk, 1, csz, f)) > 0) {
        if (httpd_resp_send_chunk(r, chunk, (ssize_t)n) != ESP_OK) { err = ESP_FAIL; break; }
        total += n;
        pl_touch();
    }
    free(chunk);
    fclose(f);
    if (err == ESP_OK) httpd_resp_send_chunk(r, NULL, 0);
    uint32_t ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
    ESP_LOGI(TAG, "download %u B in %u ms (%u KB/s)%s", (unsigned)total, (unsigned)ms,
             ms ? (unsigned)((uint64_t)total * 1000 / 1024 / ms) : 0, err == ESP_OK ? "" : " ABORTED");
    return err;
}

static esp_err_t h_sd_get_file(httpd_req_t *r) {
    pl_xfer_begin();
    esp_err_t e = h_sd_get_file_inner(r);
    pl_xfer_end();
    return e;
}

static esp_err_t save_http_body_to_sd_inner(httpd_req_t *r, const char *path, bool reload_wf) {
    if (!pl_sd_valid_path(path) || strcmp(path, SD_MOUNT_POINT) == 0) {
        httpd_resp_set_status(r, "400 Bad Request");
        return httpd_resp_sendstr(r, "{\"error\":\"path\"}");
    }
    if (!sd_card_is_mounted() && !sd_card_mount()) {
        httpd_resp_set_status(r, "503 Service Unavailable");
        return httpd_resp_sendstr(r, "{\"error\":\"sd\"}");
    }
    if (!pl_sd_up_begin(path, (uint32_t)r->content_len, reload_wf)) {
        httpd_resp_set_status(r, "500 Internal Server Error");
        return httpd_resp_sendstr(r, "{\"error\":\"open (use 8.3 filename)\"}");
    }
    size_t bsz = 16384;
    char *buf = heap_caps_malloc(bsz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!buf) { bsz = 8192; buf = heap_caps_malloc(bsz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); }
    if (!buf) { bsz = 4096; buf = malloc(bsz); }
    if (!buf) { pl_sd_up_abort(); return httpd_resp_send_500(r); }
    size_t rem = r->content_len;
    bool ok = true;
    int64_t t0 = esp_timer_get_time();
    while (rem > 0) {
        pl_touch();
        int n = httpd_req_recv(r, buf, rem > bsz ? bsz : rem);
        if (n <= 0) {
            if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
            ok = false;
            break;
        }
        if (!pl_sd_up_write((uint32_t)(r->content_len - rem), (const uint8_t *)buf, (size_t)n)) {
            ok = false;
            break;
        }
        rem -= (size_t)n;
    }
    free(buf);
    {
        uint32_t ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
        size_t got = r->content_len - rem;
        ESP_LOGI(TAG, "upload %u B in %u ms (%u KB/s)%s", (unsigned)got, (unsigned)ms,
                 ms ? (unsigned)((uint64_t)got * 1000 / 1024 / ms) : 0, ok ? "" : " FAILED");
    }
    if (!ok || !pl_sd_up_finish()) {
        pl_sd_up_abort();
        httpd_resp_set_status(r, "500 Internal Server Error");
        return httpd_resp_sendstr(r, "{\"ok\":false}");
    }
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_sendstr(r, "{\"ok\":true}");
}

static esp_err_t save_http_body_to_sd(httpd_req_t *r, const char *path, bool reload_wf) {
    pl_xfer_begin();
    esp_err_t e = save_http_body_to_sd_inner(r, path, reload_wf);
    pl_xfer_end();
    return e;
}

static esp_err_t h_sd_post_file(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    char path[256] = {0};
    if (!http_get_query_param(r, "path", path, sizeof(path))) {
        httpd_resp_set_status(r, "400 Bad Request");
        return httpd_resp_sendstr(r, "{\"error\":\"path\"}");
    }
    return save_http_body_to_sd(r, path, false);
}

static esp_err_t h_sd_mkdir(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    char buf[320];
    if (read_json_body(r, buf, sizeof(buf)) != ESP_OK) { httpd_resp_set_status(r, "400 Bad Request"); return httpd_resp_sendstr(r, "{\"ok\":false}"); }
    cJSON *j = cJSON_Parse(buf);
    const cJSON *p = j ? cJSON_GetObjectItem(j, "path") : NULL;
    bool ok = cJSON_IsString(p) && pl_sd_mkdir(p->valuestring);
    cJSON_Delete(j);
    httpd_resp_set_type(r, "application/json");
    if (!ok) httpd_resp_set_status(r, "400 Bad Request");
    return httpd_resp_sendstr(r, ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

static esp_err_t h_sd_rm(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    char buf[320];
    if (read_json_body(r, buf, sizeof(buf)) != ESP_OK) { httpd_resp_set_status(r, "400 Bad Request"); return httpd_resp_sendstr(r, "{\"ok\":false}"); }
    cJSON *j = cJSON_Parse(buf);
    const cJSON *p = j ? cJSON_GetObjectItem(j, "path") : NULL;
    bool ok = false;
    if (cJSON_IsString(p)) {
        bool is_wf = pl_sd_is_watchface_path(p->valuestring);
        ok = pl_sd_rm_recursive(p->valuestring);
        if (ok && is_wf) ui_reload_watchface();
    }
    cJSON_Delete(j);
    httpd_resp_set_type(r, "application/json");
    if (!ok) httpd_resp_set_status(r, "400 Bad Request");
    return httpd_resp_sendstr(r, ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

static esp_err_t h_sd_mv(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    char buf[580];
    if (read_json_body(r, buf, sizeof(buf)) != ESP_OK) { httpd_resp_set_status(r, "400 Bad Request"); return httpd_resp_sendstr(r, "{\"ok\":false}"); }
    cJSON *j = cJSON_Parse(buf);
    const cJSON *f = j ? cJSON_GetObjectItem(j, "from") : NULL;
    const cJSON *t = j ? cJSON_GetObjectItem(j, "to") : NULL;
    bool ok = false;
    if (cJSON_IsString(f) && cJSON_IsString(t)) {
        bool is_wf = pl_sd_is_watchface_path(f->valuestring) || pl_sd_is_watchface_path(t->valuestring);
        ok = pl_sd_mv(f->valuestring, t->valuestring);
        if (ok && is_wf) ui_reload_watchface();
    }
    cJSON_Delete(j);
    httpd_resp_set_type(r, "application/json");
    if (!ok) httpd_resp_set_status(r, "400 Bad Request");
    return httpd_resp_sendstr(r, ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

static esp_err_t h_watchface_post(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    if (r->content_len == 0 || r->content_len > 512 * 1024) {
        httpd_resp_set_status(r, "400 Bad Request");
        return httpd_resp_sendstr(r, "{\"error\":\"size\"}");
    }
    return save_http_body_to_sd(r, SD_MOUNT_POINT "/WFACE.JPG", true);
}

static esp_err_t h_watchface_del(httpd_req_t *r) {
    cors(r);
    if (!authorised(r)) { httpd_resp_set_status(r, "401 Unauthorized"); return httpd_resp_sendstr(r, "{\"error\":\"locked\"}"); }
    bool ok = pl_sd_clear_watchface();
    httpd_resp_set_type(r, "application/json");
    if (!ok) httpd_resp_set_status(r, "503 Service Unavailable");
    return httpd_resp_sendstr(r, ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

static void http_start(void) {
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.server_port = HTTP_PORT;
    c.ctrl_port = 32769;
    c.max_uri_handlers = 16;
    c.stack_size = 8192;
    c.recv_wait_timeout = 10;
    c.send_wait_timeout = 10;
    c.lru_purge_enable = true;
    c.uri_match_fn = httpd_uri_match_wildcard;
    if (httpd_start(&s_http, &c) != ESP_OK) { ESP_LOGE(TAG, "http start failed"); return; }

    static const httpd_uri_t uris[] = {
        { .uri = "/api/status",    .method = HTTP_GET,     .handler = h_status },
        { .uri = "/api/cmd",       .method = HTTP_POST,    .handler = h_cmd },
        { .uri = "/api/timekeep",  .method = HTTP_GET,     .handler = h_timekeep },
        { .uri = "/api/wifi/scan", .method = HTTP_GET,     .handler = h_wifi_scan },
        { .uri = "/api/sd/ls",     .method = HTTP_GET,     .handler = h_sd_ls },
        { .uri = "/api/sd/file",   .method = HTTP_GET,     .handler = h_sd_get_file },
        { .uri = "/api/sd/file",   .method = HTTP_POST,    .handler = h_sd_post_file },
        { .uri = "/api/sd/mkdir",  .method = HTTP_POST,    .handler = h_sd_mkdir },
        { .uri = "/api/sd/rm",     .method = HTTP_POST,    .handler = h_sd_rm },
        { .uri = "/api/sd/mv",     .method = HTTP_POST,    .handler = h_sd_mv },
        { .uri = "/api/watchface", .method = HTTP_POST,    .handler = h_watchface_post },
        { .uri = "/api/watchface", .method = HTTP_DELETE,  .handler = h_watchface_del },
        { .uri = "/api/*",         .method = HTTP_OPTIONS, .handler = h_options },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(s_http, &uris[i]);
    }
    ESP_LOGI(TAG, "HTTP API on :%d", HTTP_PORT);
}

#ifdef PL_HAVE_BLE

static const ble_uuid128_t UUID_SVC = BLE_UUID128_INIT(0xde,0xc0,0xc4,0xa7,0x57,0x5e,0x11,0x9c,0x5b,0x4f,0x0e,0x3a,0x00,0x10,0x1c,0x7d);
static const ble_uuid128_t UUID_STA = BLE_UUID128_INIT(0xde,0xc0,0xc4,0xa7,0x57,0x5e,0x11,0x9c,0x5b,0x4f,0x0e,0x3a,0x01,0x10,0x1c,0x7d);
static const ble_uuid128_t UUID_CMD = BLE_UUID128_INIT(0xde,0xc0,0xc4,0xa7,0x57,0x5e,0x11,0x9c,0x5b,0x4f,0x0e,0x3a,0x02,0x10,0x1c,0x7d);
static const ble_uuid128_t UUID_DAT = BLE_UUID128_INIT(0xde,0xc0,0xc4,0xa7,0x57,0x5e,0x11,0x9c,0x5b,0x4f,0x0e,0x3a,0x03,0x10,0x1c,0x7d);

static uint16_t s_sta_handle;
static uint16_t s_dat_handle;
static uint16_t s_phone_conn = BLE_HS_CONN_HANDLE_NONE;
static bool s_synced = false;
static uint8_t s_addr_type;
static bool s_ble_running = false;
static volatile bool s_ble_stopping = false;

static int gap_cb(struct ble_gap_event *ev, void *arg);

// Battery saver, advertising: 100-200 ms for the first 30 s (quick reconnect), then ~1 s (Apple's recommended slow interval for
// accessories; a bonded iPhone still reconnects within a second or two). Waking the screen switches back to fast.
#define ADV_FAST_MS 30000
static bool s_adv_slow = false;

static void advertise(void) {
    if (s_ble_stopping) return;
    // Advertising packet: flags + "List of 128-bit Service Solicitation UUIDs" (AD type 0x15) = the ANCS service.
    // That is how an iPhone learns that this accessory wants notifications (ANCS). Name + our own service UUID
    // go into the scan response, which iOS merges with the advertisement.
    static const uint8_t ancs_sol[16] = { ANCS_UUID_SVC_LE };
    uint8_t ad[3 + 2 + 16];
    size_t n = 0;
    ad[n++] = 2;  ad[n++] = 0x01; ad[n++] = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    ad[n++] = 17; ad[n++] = 0x15; memcpy(ad + n, ancs_sol, sizeof(ancs_sol)); n += sizeof(ancs_sol);
    int rc = ble_gap_adv_set_data(ad, (int)n);
    if (rc) { ESP_LOGE(TAG, "adv data rc=%d", rc); return; }
    struct ble_hs_adv_fields f; memset(&f, 0, sizeof(f));
    f.uuids128 = (ble_uuid128_t *)&UUID_SVC; f.num_uuids128 = 1; f.uuids128_is_complete = 1;
    const char *name = "EspWatch"; f.name = (uint8_t *)name; f.name_len = strlen(name); f.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&f);
    if (rc) { ESP_LOGE(TAG, "scan response rc=%d", rc); return; }
    struct ble_gap_adv_params p; memset(&p, 0, sizeof(p));
    p.conn_mode = BLE_GAP_CONN_MODE_UND; p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    int32_t dur = BLE_HS_FOREVER;
    bool eco = eco_active();
    if (eco && s_adv_slow) {
        // An iPhone that is already bonded (ANCS notifications) finds the watch again through this advertisement, and
        // iOS scans for it only in short bursts while the screen is off: 1 s advertising makes that reconnect slow or
        // unreliable, so with a bonded phone stay at ~0.4-0.55 s. Nothing bonded yet: the slowest recommended interval.
        int bonds = 0;
        ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &bonds);
        if (bonds > 0) { p.itvl_min = BLE_GAP_ADV_ITVL_MS(417); p.itvl_max = BLE_GAP_ADV_ITVL_MS(546); }
        else           { p.itvl_min = BLE_GAP_ADV_ITVL_MS(1022); p.itvl_max = BLE_GAP_ADV_ITVL_MS(1285); }
    } else {
        p.itvl_min = BLE_GAP_ADV_ITVL_MS(100); p.itvl_max = BLE_GAP_ADV_ITVL_MS(200);
        if (eco) dur = ADV_FAST_MS;                      // then BLE_GAP_EVENT_ADV_COMPLETE -> slow advertising
    }
    rc = ble_gap_adv_start(s_addr_type, NULL, dur, &p, gap_cb, NULL);
    if (rc && rc != BLE_HS_EALREADY) ESP_LOGW(TAG, "adv start rc=%d", rc);
    ndbg("BLE advertise %s rc=%d (eco=%d)", (eco && s_adv_slow) ? "SLOW 1.0-1.3 s" : "fast 100-200 ms", rc, eco);
}

// Battery saver, connection interval. FAST: 30-45 ms (commands, file transfer, ANCS discovery). ECO: 200-230 ms with slave latency 1, only while Power saving is ON
// (the watch may skip two events when it has nothing to send; an iPhone notification still arrives within ~0.7 s).
// Values follow Apple's accessory rules: max interval x (latency+1) <= 2 s, min + 15 ms <= max, timeout 2..6 s and > 3x max x (latency+1).
static uint8_t s_conn_mode = 0;                   // 0 = unknown (iPhone's own choice), 1 = fast, 2 = eco
static uint32_t s_fast_until_ms = 0;
static esp_timer_handle_t s_eco_timer = NULL;

static void conn_apply(bool fast) {
    if (s_phone_conn == BLE_HS_CONN_HANDLE_NONE || !s_synced) return;
    uint8_t want = fast ? 1 : 2;
    if (want == s_conn_mode) return;
    struct ble_gap_upd_params up; memset(&up, 0, sizeof(up));
    if (fast) { up.itvl_min = 24;  up.itvl_max = 36;  up.latency = 0; up.supervision_timeout = 400; }
    else      { up.itvl_min = 160; up.itvl_max = 184; up.latency = 1; up.supervision_timeout = 600; }
    int rc = ble_gap_update_params(s_phone_conn, &up);
    ndbg("BLE conn params request: %s itvl=%u-%u lat=%u timeout=%u rc=%d", fast ? "FAST" : "ECO/slow", up.itvl_min, up.itvl_max, up.latency, up.supervision_timeout, rc);
    if (rc == 0) { s_conn_mode = want; ESP_LOGI(TAG, "BLE connection: %s interval requested", fast ? "fast" : "slow (battery saver)"); }
    else ESP_LOGW(TAG, "connection update rc=%d", rc);
}

static void eco_timer_cb(void *arg) {
    (void)arg;
    int32_t left = (int32_t)(s_fast_until_ms - pl_now_ms());
    if (left > 0) { esp_timer_start_once(s_eco_timer, (uint64_t)left * 1000ULL + 1000ULL); return; }   // activity extended the window
    if (eco_active()) conn_apply(false);
}

static void pl_fast(uint32_t ms) {
    if (s_phone_conn == BLE_HS_CONN_HANDLE_NONE) return;
    uint32_t until = pl_now_ms() + ms;
    if ((int32_t)(until - s_fast_until_ms) > 0) s_fast_until_ms = until;
    conn_apply(true);
    if (eco_active() && s_eco_timer && !esp_timer_is_active(s_eco_timer))
        esp_timer_start_once(s_eco_timer, (uint64_t)ms * 1000ULL + 1000ULL);
}

static void conn_retune(void) {
    if (!eco_active()) {
        conn_apply(true);                                              // saver off: stay fast
        if (s_synced && s_phone_conn == BLE_HS_CONN_HANDLE_NONE && s_adv_slow) { ble_gap_adv_stop(); s_adv_slow = false; advertise(); }
    } else {
        pl_fast(3000);                                                 // back to slow after 3 s
    }
}

void phone_link_power_changed(void) { conn_retune(); }   // Power saving switch changed (watch or phone)

void phone_link_wake(void) {
    if (s_synced && !s_ble_stopping && s_phone_conn == BLE_HS_CONN_HANDLE_NONE && s_adv_slow) {
        ble_gap_adv_stop();
        s_adv_slow = false;
        advertise();                                                   // fast again for ADV_FAST_MS
    }
}

static int gap_cb(struct ble_gap_event *ev, void *arg) {
    (void)arg;
    ancs_on_gap_event(ev);          // iPhone notifications (ANCS): sees connect / disconnect / encryption / notifications
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(TAG, "phone %s (status %d)", ev->connect.status == 0 ? "connected" : "failed", ev->connect.status);
        if (ev->connect.status == 0) {
            s_phone_conn = ev->connect.conn_handle;
            s_conn_mode = 0;
            pl_fast(20000);                  // pairing + ANCS discovery are many small round trips: keep them quick, then go slow
        } else {
            s_phone_conn = BLE_HS_CONN_HANDLE_NONE;
            advertise();
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "phone disconnected (reason %d)", ev->disconnect.reason);
        s_phone_conn = BLE_HS_CONN_HANDLE_NONE;
        s_conn_mode = 0;
        pl_sd_ble_get_abort();
        pl_sd_up_abort();
        s_adv_slow = false;                  // a phone just left: fast advertising again for a while
        advertise();
        return 0;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        s_adv_slow = true;                   // nobody connected for ADV_FAST_MS: advertise slowly
        advertise();
        return 0;
    case BLE_GAP_EVENT_NOTIFY_RX:
        pl_fast(5000);                       // iPhone notification (ANCS): fetching its text is a few round trips
        return 0;
    case BLE_GAP_EVENT_SUBSCRIBE:
        pl_fast(10000);                      // the phone app just opened
        if (ev->subscribe.attr_handle == s_sta_handle) ble_notify_status();
        return 0;
    case BLE_GAP_EVENT_ENC_CHANGE:
        if (ev->enc_change.status != 0) {
            ESP_LOGW(TAG, "encryption failed (%d) - if watch flash/NVS was erased, forget EspWatch in iOS Settings > Bluetooth",
                     ev->enc_change.status);
        } else {
            ESP_LOGI(TAG, "encryption status 0 (paired)");
        }
        return 0;
    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        struct ble_gap_conn_desc d;
        if (ble_gap_conn_find(ev->repeat_pairing.conn_handle, &d) == 0) ble_store_util_delete_peer(&d.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
    case BLE_GAP_EVENT_MTU:
        return 0;
    default:
        return 0;
    }
}

static int chr_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    (void)arg;
    if (attr == s_dat_handle) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) return os_mbuf_append(ctxt->om, "{}", 2) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        char out[512];
        // A read comes from a real connection (key + full state); a notification is built with conn == NONE: compact, no key.
        bool is_read = (conn != BLE_HS_CONN_HANDLE_NONE);
        int n = build_status(out, sizeof(out), is_read, is_read);
        return os_mbuf_append(ctxt->om, out, n) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len == 0 || len > 512) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        pl_touch();
        pl_fast(10000);                      // phone app is talking to the watch (command / BLE file transfer)
        uint8_t buf[513];
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf) - 1, &len) != 0) return BLE_ATT_ERR_UNLIKELY;
        if (buf[0] == 0x02 && len > 5) {
            uint32_t off = (uint32_t)buf[1] | ((uint32_t)buf[2] << 8) | ((uint32_t)buf[3] << 16) | ((uint32_t)buf[4] << 24);
            return pl_sd_up_write(off, buf + 5, (size_t)(len - 5)) ? 0 : BLE_ATT_ERR_VALUE_NOT_ALLOWED;
        }
        buf[len] = '\0';
        bool ok = exec_command((const char *)buf, len, true);
        ble_notify_status();
        return ok ? 0 : BLE_ATT_ERR_VALUE_NOT_ALLOWED;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def GATT_SVCS[] = {
    { .type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &UUID_SVC.u,
      .characteristics = (struct ble_gatt_chr_def[]) {
        { .uuid = &UUID_STA.u, .access_cb = chr_access, .val_handle = &s_sta_handle,
          .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_NOTIFY },
        { .uuid = &UUID_CMD.u, .access_cb = chr_access,
          .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC },
        { .uuid = &UUID_DAT.u, .access_cb = chr_access, .val_handle = &s_dat_handle,
          .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_NOTIFY },
        { 0 } } },
    { 0 }
};

static void ble_notify_status(void) { if (s_synced) ble_gatts_chr_updated(s_sta_handle); }

static void ble_adv_pause(bool pause) {
    if (!s_synced || s_phone_conn != BLE_HS_CONN_HANDLE_NONE) return;   // a phone is connected: nothing to do
    if (pause) ble_gap_adv_stop();
    else advertise();
}

static void ble_send_dat(const uint8_t *data, size_t len) {
    pl_touch();
    if (!s_synced || s_phone_conn == BLE_HS_CONN_HANDLE_NONE) return;
    for (int attempt = 0; attempt < 25; attempt++) {
        struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
        if (!om) { vTaskDelay(pdMS_TO_TICKS(15)); continue; }
        int rc = ble_gatts_notify_custom(s_phone_conn, s_dat_handle, om);
        if (rc == 0) return;
        if (rc != BLE_HS_ENOMEM && rc != BLE_HS_EBUSY) return;
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

static void on_sync(void) {
    if (ble_hs_util_ensure_addr(0) != 0 || ble_hs_id_infer_auto(0, &s_addr_type) != 0) { ESP_LOGE(TAG, "no BLE address"); return; }
    s_synced = true;
    s_adv_slow = false;
    advertise();
    ESP_LOGI(TAG, "BLE advertising as EspWatch");
    ndbg("BLE host synced, advertising as EspWatch");
}
static void on_reset(int reason) { s_synced = false; s_phone_conn = BLE_HS_CONN_HANDLE_NONE; s_conn_mode = 0; ESP_LOGW(TAG, "host reset %d", reason); ndbg("BLE HOST RESET reason=%d", reason); }
static void host_task(void *p) { (void)p; nimble_port_run(); nimble_port_freertos_deinit(); }

static bool ble_start(void) {
    if (s_ble_running) return true;
    s_ble_stopping = false;
    if (nimble_port_init() != ESP_OK) { ESP_LOGE(TAG, "nimble init failed"); ndbg("BLE nimble_port_init FAILED (out of memory?)"); return false; }
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_att_set_preferred_mtu(247);
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set("EspWatch");
    if (ble_gatts_count_cfg(GATT_SVCS) || ble_gatts_add_svcs(GATT_SVCS)) {
        ESP_LOGE(TAG, "gatt registration failed");
        nimble_port_deinit();
        return false;
    }
    ble_store_config_init();
    nimble_port_freertos_init(host_task);
    s_ble_running = true;
    ESP_LOGI(TAG, "Bluetooth ON");
    ndbg("BLE Bluetooth ON (NimBLE started)");
    return true;
}

// Full shutdown: no advertising, host task ended, controller released (radio really off).
static void ble_stop(void) {
    if (!s_ble_running) return;
    s_ble_stopping = true;                                   // gap_cb must not restart advertising now
    if (s_phone_conn != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(s_phone_conn, BLE_ERR_REM_USER_CONN_TERM);
        for (int i = 0; i < 30 && s_phone_conn != BLE_HS_CONN_HANDLE_NONE; i++) vTaskDelay(pdMS_TO_TICKS(50));
    }
    ble_gap_adv_stop();
    pl_sd_ble_get_abort();
    pl_sd_up_abort();
    s_synced = false;
    s_phone_conn = BLE_HS_CONN_HANDLE_NONE;
    int rc = nimble_port_stop();
    if (rc != 0) { ESP_LOGE(TAG, "nimble_port_stop rc=%d", rc); s_ble_stopping = false; return; }
    vTaskDelay(pdMS_TO_TICKS(50));
    nimble_port_deinit();
    s_ble_running = false;
    ESP_LOGI(TAG, "Bluetooth OFF");
    ndbg("BLE Bluetooth OFF");
}

bool phone_link_ble_up(void) { return s_synced; }
bool phone_link_ble_connected(void) { return s_phone_conn != BLE_HS_CONN_HANDLE_NONE; }

#else
static void ble_notify_status(void) {}
static void ble_adv_pause(bool pause) { (void)pause; }
static void ble_send_dat(const uint8_t *data, size_t len) { (void)data; (void)len; }
static bool ble_start(void) { ESP_LOGW(TAG, "NimBLE peripheral role not enabled in sdkconfig: Bluetooth link disabled"); return false; }
static void ble_stop(void) {}
bool phone_link_ble_up(void) { return false; }
bool phone_link_ble_connected(void) { return false; }
static void pl_fast(uint32_t ms) { (void)ms; }
static void conn_retune(void) {}
void phone_link_wake(void) {}
void phone_link_power_changed(void) {}
#endif

static void ip_event(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg; (void)base; (void)id; (void)data;
    ble_notify_status();
}

// Wi-Fi join progress -> phone. The callback runs on the system event task, so it only pokes a worker.
static TaskHandle_t s_wrep_task = NULL;

static void on_wifi_event(void) {
    ble_notify_status();
    if (s_wrep_task) xTaskNotifyGive(s_wrep_task);
}

static void wifi_report_task(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(150));      // coalesce bursts of events
        ulTaskNotifyTake(pdTRUE, 0);
        char ssid[33], ip[16];
        const char *mode = "off";
        wifi_app_link_info(ssid, sizeof(ssid), ip, sizeof(ip), &mode);
        const char *st = wifi_app_link_state_str();
        cJSON *j = cJSON_CreateObject();
        if (!j) continue;
        cJSON_AddStringToObject(j, "s", st);
        if (!strcmp(st, "ok")) {
            cJSON_AddStringToObject(j, "ssid", ssid);
            cJSON_AddStringToObject(j, "ip", ip);
            cJSON_AddNumberToObject(j, "rssi", wifi_app_rssi());
        } else if (!strcmp(st, "failed")) {
            cJSON_AddStringToObject(j, "why", wifi_app_fail_reason());
        }
        char *s = cJSON_PrintUnformatted(j);
        cJSON_Delete(j);
        if (!s) continue;
        char line[160];
        int n = snprintf(line, sizeof(line), "WIFI:%s\n", s);
        free(s);
        if (n > 0 && n < (int)sizeof(line)) ble_send_dat((const uint8_t *)line, (size_t)n);
    }
}

// A hotspot left on keeps the radio at full power (~100+ mA). Nobody used it for 10 minutes -> reboot back to
// normal Wi-Fi client mode (the hotspot is only ever started on request, so a reboot returns to the saved network).
#define AP_IDLE_MS (10u * 60u * 1000u)
// The hotspot idle clock has its OWN timestamp. It used to call pl_touch() every 30 s while Wi-Fi was not in AP mode,
// which made phone_link_busy() true for 4 s out of every 30 s (13 % of the time): low_power_boost() then switched the
// CPU back to 240 MHz with light sleep disabled, over and over, all night, even though nothing was happening.
static volatile uint32_t s_ap_ref_ms = 0;
static void ap_idle_cb(void *arg) {
    (void)arg;
    uint32_t now = pl_now_ms();
    if (wifi_app_link_state() != WIFI_LINK_AP) { s_ap_ref_ms = now; return; }   // restart the idle clock whenever not in AP mode
    uint32_t last = s_ap_ref_ms;
    if ((int32_t)(s_act_ms - last) > 0) last = s_act_ms;                         // the later of "hotspot started" and "last activity"
    if (!phone_link_busy() && (uint32_t)(now - last) > AP_IDLE_MS) {
        ESP_LOGW(TAG, "hotspot idle for 10 min -> restarting to save battery");
        esp_restart();
    }
}

void phone_link_start(void) {
    pl_touch();
    {
        static esp_timer_handle_t t;
        esp_timer_create_args_t a = { .callback = ap_idle_cb, .name = "ap_idle" };
        if (esp_timer_create(&a, &t) == ESP_OK) esp_timer_start_periodic(t, 30ULL * 1000000ULL);
    }
    load_or_create_key();
    s_ctl_q = xQueueCreate(12, sizeof(ctl_msg_t));
    if (s_ctl_q) xTaskCreate(ctl_task, "pl_ctl", 6144, NULL, 4, NULL);
#ifdef PL_HAVE_BLE
    { const esp_timer_create_args_t a = { .callback = eco_timer_cb, .name = "ble_eco" }; if (esp_timer_create(&a, &s_eco_timer) != ESP_OK) s_eco_timer = NULL; }
#endif
    ancs_init();                               // iPhone notifications (ANCS): history, app list, worker task
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, ip_event, NULL);
    xTaskCreate(wifi_report_task, "pl_wrep", 4096, NULL, 3, &s_wrep_task);
    wifi_app_set_event_cb(on_wifi_event);
    http_start();
    s_bt_want = load_bt_pref();                // Bluetooth is ON unless the user switched it off in Settings (saved in NVS)
    if (s_bt_want) { if (!ble_start()) s_bt_want = false; }
    else ESP_LOGI(TAG, "Bluetooth is OFF (switched off in Settings)");
}

// ---- Bluetooth on/off from the Settings screen ----
static void bt_worker(void *arg) {
    bool on = (bool)(intptr_t)arg;
    if (on) { if (!ble_start()) s_bt_want = false; }
    else ble_stop();
    s_bt_busy = false;
    vTaskDelete(NULL);
}

bool phone_link_bt_enabled(void) { return s_bt_want; }
bool phone_link_bt_busy(void) { return s_bt_busy; }

void phone_link_bt_set(bool on) {
    if (s_bt_busy || on == s_bt_want) return;
    s_bt_busy = true;
    s_bt_want = on;
    save_bt_pref(on);
    if (xTaskCreate(bt_worker, "bt_switch", 6144, (void *)(intptr_t)on, 4, NULL) != pdPASS) s_bt_busy = false;
}
