// File: Smartwatch_OS/main/wifi_app.h
#ifndef WIFI_APP_H
#define WIFI_APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    char ssid[33];
    int8_t rssi;
    uint8_t channel;
    bool secure;
} wifi_scan_entry_t;

void init_wifi(void);
void start_ap_mode_task(void);
bool get_wifi_connected_status(void);
int get_reboot_timer(void);
void decrement_reboot_timer(void);

// Wi-Fi initialization state check
bool is_wifi_initialized(void);

// Wi-Fi enable/disable controls
bool is_wifi_enabled(void);
void toggle_wifi(void);          // saved in NVS; Wi-Fi is OFF at boot until the user switches it on in Settings
void wifi_app_apply_ps(void);    // re-apply the Wi-Fi power-save mode (after Power saving was changed)

// Sync system time to the hardware PCF85063 RTC
void sync_external_rtc_time(void);

// Camera streaming needs exclusive use of the radio on a fixed channel.
esp_err_t wifi_app_radio_acquire(uint8_t channel);
void wifi_app_radio_release(void);

// Join progress / result, reported to the phone app (phone_link.c)
typedef enum {
    WIFI_LINK_OFF,         // radio off
    WIFI_LINK_IDLE,        // radio on, no saved network
    WIFI_LINK_CONNECTING,  // trying to join the saved network
    WIFI_LINK_CONNECTED,   // joined and has an IP
    WIFI_LINK_FAILED,      // could not join (see wifi_app_fail_reason)
    WIFI_LINK_AP           // watch is hosting Smartwatch_AP
} wifi_link_state_t;

typedef void (*wifi_app_event_cb_t)(void);       // called from the system event task: keep it tiny
void wifi_app_set_event_cb(wifi_app_event_cb_t cb);
wifi_link_state_t wifi_app_link_state(void);
const char *wifi_app_link_state_str(void);       // "off" "idle" "connecting" "ok" "failed" "ap"
const char *wifi_app_fail_reason(void);          // human text, valid when state is FAILED
int wifi_app_rssi(void);                         // dBm, 0 when not joined

// Power / throughput
void wifi_app_set_deep_sleep(bool deep);   // screen off + idle: Wi-Fi modem sleeps longer (MAX_MODEM)
void wifi_app_set_transfer(bool on);       // big file transfer running: Wi-Fi power save off for speed

// Used by phone_link.c (phone app over BLE / HTTP)
void wifi_app_link_info(char *ssid, size_t ssid_max, char *ip, size_t ip_max, const char **mode);
bool wifi_app_set_time(long epoch, long tz_min);
bool wifi_app_set_credentials(const char *ssid, const char *pass, const char *identity);
esp_err_t wifi_app_scan_networks(wifi_scan_entry_t *out, int max_out, int *out_count);

#endif // WIFI_APP_H