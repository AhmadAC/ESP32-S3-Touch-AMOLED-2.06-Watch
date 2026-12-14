// File: Smartwatch_OS/main/robot_link.c
#include "robot_link.h"
#include "wifi_app.h"
#include "sd_card.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_idf_version.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#if __has_include("esp_coexist.h")
#include "esp_coexist.h"
#define RL_HAVE_COEX 1
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "ROBOT_LINK";

static robot_cfg_t s_cfg;
static bool s_open = false;
static volatile bool s_tx_ok = false;
static uint8_t s_peer[6];
static uint8_t s_default_peer[6];
static volatile robot_link_rx_cb_t s_rx_cb = NULL;
static volatile uint8_t s_cur_channel = 1;          // the channel the app last asked for (servo / dog hop through them)
static esp_timer_handle_t s_guard_timer = NULL;

static const uint8_t BCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
static volatile uint32_t s_tx_sent = 0;             // frames accepted by esp_now_send()
static volatile uint32_t s_tx_failed = 0;           // unicast frames the receiver did not acknowledge
static volatile uint32_t s_fail_streak = 0;
static wifi_bandwidth_t s_saved_bw = WIFI_BW_HT40;
static bool s_bw_saved = false;

// Radio guard. While a robot app is open the Wi-Fi radio must sit on one channel with power save off, and it
// has to win the air time against Bluetooth: the iPhone (ANCS) link keeps a BLE connection alive all the time,
// and with the default "balanced" coexistence ESP-NOW broadcasts / replies get lost, so the Servo / Car apps
// searched forever. This (1) tells the coexistence arbiter to prefer Wi-Fi while a robot app is open and
// (2) once a second puts back anything another module changed (power save mode, channel, Wi-Fi mode).
static void guard_cb(void *arg) {
    (void)arg;
    if (!s_open) return;
    wifi_mode_t m = WIFI_MODE_NULL;
    if (esp_wifi_get_mode(&m) != ESP_OK || m == WIFI_MODE_NULL) return;     // radio is being torn down
    wifi_ps_type_t ps;
    if (esp_wifi_get_ps(&ps) == ESP_OK && ps != WIFI_PS_NONE) {
        ESP_LOGW(TAG, "power save was switched on (%d): turning it off again", (int)ps);
        esp_wifi_set_ps(WIFI_PS_NONE);
    }
    uint8_t pri = 0; wifi_second_chan_t sec;
    if (esp_wifi_get_channel(&pri, &sec) == ESP_OK && pri != s_cur_channel && s_cur_channel >= 1) {
        ESP_LOGW(TAG, "radio left channel %d for %d: putting it back", s_cur_channel, pri);
        esp_wifi_set_channel(s_cur_channel, WIFI_SECOND_CHAN_NONE);
    }
}

static void cfg_defaults(robot_cfg_t *c) {
    memset(c, 0, sizeof(*c));
    c->channel = 1;
    memset(c->car_mac, 0xFF, 6);
    memset(c->hand_mac, 0xFF, 6);
    memset(c->servo_mac, 0xFF, 6);
    memset(c->dog_mac, 0xFF, 6);
    c->speed = 70;
    c->turn_throttle = 0;
    c->roll_sign = c->pitch_sign = c->yaw_sign = 1;
}

static bool parse_mac(const char *s, uint8_t out[6]) {
    unsigned v[6];
    if (sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
    for (int i = 0; i < 6; i++) out[i] = (uint8_t)v[i];
    return true;
}

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void cfg_load(robot_cfg_t *c) {
    cfg_defaults(c);
    if (!sd_card_mount()) { ESP_LOGW(TAG, "no SD card: using default settings"); return; }
    FILE *f = fopen(SD_MOUNT_POINT "/robot.cfg", "r");
    if (!f) { ESP_LOGI(TAG, "no /sdcard/robot.cfg: broadcast on channel %d", c->channel); return; }
    char line[96];
    while (fgets(line, sizeof(line), f)) {
        char *hash = strchr(line, '#'); if (hash) *hash = 0;
        char *eq = strchr(line, '='); if (!eq) continue;
        *eq = 0;
        char *k = line, *v = eq + 1;
        while (*k == ' ' || *k == '\t') k++;
        for (char *p = k + strlen(k); p > k && (p[-1] == ' ' || p[-1] == '\t'); ) *--p = 0;
        while (*v == ' ' || *v == '\t') v++;
        for (char *p = v + strlen(v); p > v && (p[-1] == ' ' || p[-1] == '\t' || p[-1] == '\r' || p[-1] == '\n'); ) *--p = 0;
        if (!strcmp(k, "channel")) c->channel = (uint8_t)clampi(atoi(v), 1, 13);
        else if (!strcmp(k, "car_mac")) parse_mac(v, c->car_mac);
        else if (!strcmp(k, "hand_mac")) parse_mac(v, c->hand_mac);
        else if (!strcmp(k, "servo_mac")) parse_mac(v, c->servo_mac);
        else if (!strcmp(k, "dog_mac")) parse_mac(v, c->dog_mac);
        else if (!strcmp(k, "speed")) c->speed = (uint8_t)clampi(atoi(v), 20, 100);
        else if (!strcmp(k, "turn_throttle")) c->turn_throttle = (uint8_t)clampi(atoi(v), 0, 100);
        else if (!strcmp(k, "roll_sign")) c->roll_sign = atoi(v) < 0 ? -1 : 1;
        else if (!strcmp(k, "pitch_sign")) c->pitch_sign = atoi(v) < 0 ? -1 : 1;
        else if (!strcmp(k, "yaw_sign")) c->yaw_sign = atoi(v) < 0 ? -1 : 1;
    }
    fclose(f);
    ESP_LOGI(TAG, "robot.cfg: channel %d, speed %d", c->channel, c->speed);
}

const robot_cfg_t *robot_cfg(void) { return &s_cfg; }
bool robot_link_is_open(void) { return s_open; }
bool robot_link_tx_ok(void) { return s_tx_ok; }

// Send result. ESP-NOW unicast frames are acknowledged by the receiver, broadcast frames never are, so only the
// unicast results say whether the receiver really hears us (this is what tells "linked but nothing moves" apart).
static void tx_result(const uint8_t *dst, esp_now_send_status_t status) {
    if (dst && memcmp(dst, BCAST_MAC, 6) == 0) return;
    if (status == ESP_NOW_SEND_SUCCESS) { s_fail_streak = 0; return; }
    s_tx_failed++;
    s_fail_streak++;
}
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void tx_cb(const esp_now_send_info_t *info, esp_now_send_status_t status) {
    tx_result(info ? info->des_addr : NULL, status);
}
#else
static void tx_cb(const uint8_t *mac, esp_now_send_status_t status) {
    tx_result(mac, status);
}
#endif

void robot_link_tx_stats(uint32_t *sent, uint32_t *failed) {
    if (sent) *sent = s_tx_sent;
    if (failed) *failed = s_tx_failed;
}
uint32_t robot_link_tx_fail_streak(void) { return s_fail_streak; }

static void rx_wrapper(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    robot_link_rx_cb_t cb = s_rx_cb;
    if (cb && info && info->src_addr && data) cb(info->src_addr, data, len);
}

void robot_link_set_rx_cb(robot_link_rx_cb_t cb) { s_rx_cb = cb; }

uint8_t robot_link_channel(void) {
    uint8_t pri = 0; wifi_second_chan_t sec;
    if (esp_wifi_get_channel(&pri, &sec) != ESP_OK) return 0;
    return pri;
}

esp_err_t robot_link_set_channel(uint8_t channel) {
    if (!s_open) return ESP_ERR_INVALID_STATE;
    if (channel < 1 || channel > 13) return ESP_ERR_INVALID_ARG;
    esp_err_t e = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    if (e == ESP_OK) s_cur_channel = channel;
    return e;
}

esp_err_t robot_link_set_peer(const uint8_t mac[6]) {
    if (!s_open) return ESP_ERR_INVALID_STATE;
    if (!mac) mac = s_default_peer;
    if (memcmp(mac, s_peer, 6) == 0 && esp_now_is_peer_exist(mac)) return ESP_OK;
    esp_now_peer_info_t pi = {0};
    memcpy(pi.peer_addr, mac, 6);
    pi.channel = 0;                 // 0 = whatever channel the radio is on now
    pi.ifidx = WIFI_IF_STA;
    pi.encrypt = false;
    esp_err_t e = esp_now_add_peer(&pi);
    if (e != ESP_OK && e != ESP_ERR_ESPNOW_EXIST) {
        ESP_LOGE(TAG, "set_peer: esp_now_add_peer: %s", esp_err_to_name(e));
        return e;
    }
    // The broadcast peer stays registered for the whole session: robot_link_send_broadcast() needs it.
    if (memcmp(s_peer, mac, 6) != 0 && memcmp(s_peer, BCAST_MAC, 6) != 0) esp_now_del_peer(s_peer);
    memcpy(s_peer, mac, 6);
    s_fail_streak = 0;
    return ESP_OK;
}

esp_err_t robot_link_open(robot_kind_t kind) {
    if (s_open) return ESP_OK;
    cfg_load(&s_cfg);

    if (wifi_app_link_state() == WIFI_LINK_AP) {
        ESP_LOGW(TAG, "hotspot is on: ESP-NOW needs the normal Wi-Fi mode");
        return ESP_ERR_INVALID_STATE;
    }
    // The radio can be busy for a moment (a Wi-Fi scan / connect attempt that was already running): try a few times.
    esp_err_t e = ESP_FAIL;
    for (int attempt = 1; attempt <= 3; attempt++) {
        e = wifi_app_radio_acquire(s_cfg.channel);
        if (e == ESP_OK) break;
        ESP_LOGW(TAG, "radio acquire failed (%s), attempt %d/3", esp_err_to_name(e), attempt);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
    if (e != ESP_OK) return e;
    s_cur_channel = s_cfg.channel;

    // ESP-NOW needs the Wi-Fi station interface; make sure it is really in a mode that has one.
    wifi_mode_t wm = WIFI_MODE_NULL;
    if (esp_wifi_get_mode(&wm) == ESP_OK && wm == WIFI_MODE_NULL) esp_wifi_set_mode(WIFI_MODE_STA);
#ifdef RL_HAVE_COEX
    esp_coex_preference_set(ESP_COEX_PREFER_WIFI);       // Wi-Fi (ESP-NOW) before Bluetooth while a robot app is open
#endif

    e = esp_now_init();
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "esp_now_init: %s", esp_err_to_name(e));
        wifi_app_radio_release();
        return e;
    }
    // ESP-NOW only works reliably on a plain 20 MHz channel; a 40 MHz setting left over from the router connection
    // makes the radio listen on primary + secondary channel. Remember the old value and put it back on close.
    s_bw_saved = (esp_wifi_get_bandwidth(WIFI_IF_STA, &s_saved_bw) == ESP_OK);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
    s_tx_sent = s_tx_failed = s_fail_streak = 0;

    const uint8_t *want = s_cfg.hand_mac;
    const char *kind_name = "hand";
    switch (kind) {
        case ROBOT_CAR:   want = s_cfg.car_mac;   kind_name = "car";   break;
        case ROBOT_SERVO: want = s_cfg.servo_mac; kind_name = "servo"; break;
        case ROBOT_DOG:   want = s_cfg.dog_mac;   kind_name = "dog";   break;
        default: break;
    }
    memcpy(s_peer, want, 6);
    memcpy(s_default_peer, want, 6);
    esp_now_register_recv_cb(rx_wrapper);
    esp_now_register_send_cb(tx_cb);
    {   // the broadcast peer is always there: DISCOVER goes out on it even when a unicast peer is configured
        esp_now_peer_info_t bp = {0};
        memcpy(bp.peer_addr, BCAST_MAC, 6);
        bp.channel = 0;
        bp.ifidx = WIFI_IF_STA;
        bp.encrypt = false;
        esp_err_t be = esp_now_add_peer(&bp);
        if (be != ESP_OK && be != ESP_ERR_ESPNOW_EXIST) ESP_LOGW(TAG, "broadcast peer: %s", esp_err_to_name(be));
    }
    esp_now_peer_info_t pi = {0};
    memcpy(pi.peer_addr, s_peer, 6);
    pi.channel = 0;                 // 0 = whatever channel the radio is on (set by radio_acquire)
    pi.ifidx = WIFI_IF_STA;
    pi.encrypt = false;
    e = esp_now_add_peer(&pi);
    if (e != ESP_OK && e != ESP_ERR_ESPNOW_EXIST) {
        ESP_LOGE(TAG, "esp_now_add_peer: %s", esp_err_to_name(e));
        esp_now_unregister_send_cb();
        esp_now_deinit();
        if (s_bw_saved) esp_wifi_set_bandwidth(WIFI_IF_STA, s_saved_bw);
        wifi_app_radio_release();
        return e;
    }
    s_open = true;
    s_tx_ok = true;
    if (!s_guard_timer) {
        esp_timer_create_args_t a = { .callback = guard_cb, .name = "robot_guard" };
        if (esp_timer_create(&a, &s_guard_timer) != ESP_OK) s_guard_timer = NULL;
    }
    if (s_guard_timer) esp_timer_start_periodic(s_guard_timer, 1000000);
    uint8_t my[6] = {0};
    esp_wifi_get_mac(WIFI_IF_STA, my);
    ESP_LOGI(TAG, "open: %s -> %02x:%02x:%02x:%02x:%02x:%02x on channel %d (this watch %02x:%02x:%02x:%02x:%02x:%02x)",
             kind_name, s_peer[0], s_peer[1], s_peer[2], s_peer[3], s_peer[4], s_peer[5],
             robot_link_channel(), my[0], my[1], my[2], my[3], my[4], my[5]);
    return ESP_OK;
}

void robot_link_close(void) {
    if (!s_open) return;
    s_open = false;
    if (s_guard_timer) esp_timer_stop(s_guard_timer);
#ifdef RL_HAVE_COEX
    esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
#endif
    s_rx_cb = NULL;
    esp_now_unregister_recv_cb();
    esp_now_unregister_send_cb();
    esp_now_del_peer(s_peer);
    esp_now_deinit();
    if (s_bw_saved) { esp_wifi_set_bandwidth(WIFI_IF_STA, s_saved_bw); s_bw_saved = false; }
    wifi_app_radio_release();
    ESP_LOGI(TAG, "closed (%u frames sent, %u unicast frames without ACK)", (unsigned)s_tx_sent, (unsigned)s_tx_failed);
}

static esp_err_t send_to(const uint8_t *mac, const void *pkt, size_t len) {
    esp_err_t e = esp_now_send(mac, (const uint8_t *)pkt, len);
    if (e == ESP_ERR_ESPNOW_NOT_FOUND) {                  // peer table lost the entry (e.g. after a radio restart): add it again
        esp_now_peer_info_t pi = {0};
        memcpy(pi.peer_addr, mac, 6);
        pi.channel = 0;
        pi.ifidx = WIFI_IF_STA;
        pi.encrypt = false;
        if (esp_now_add_peer(&pi) == ESP_OK) e = esp_now_send(mac, (const uint8_t *)pkt, len);
    }
    if (e == ESP_OK) s_tx_sent++;
    return e;
}

esp_err_t robot_link_send(const void *pkt, size_t len) {
    if (!s_open) return ESP_ERR_INVALID_STATE;
    esp_err_t e = send_to(s_peer, pkt, len);
    s_tx_ok = (e == ESP_OK);
    return e;
}

esp_err_t robot_link_send_broadcast(const void *pkt, size_t len) {
    if (!s_open) return ESP_ERR_INVALID_STATE;
    esp_err_t e = send_to(BCAST_MAC, pkt, len);
    s_tx_ok = (e == ESP_OK);
    return e;
}
