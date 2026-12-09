// File: Smartwatch_OS/main/low_power.c
#include "low_power.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "esp_lvgl_port.h"
#include "wifi_app.h"
#include "nvs.h"

static const char *TAG = "LOW_POWER";

static volatile bool s_active = false;
static bool s_lvgl_stopped = false;
static bool s_boost = false;

void low_power_boost(bool on)
{
    if (!s_active || on == s_boost) return;
    s_boost = on;
    esp_pm_config_t pm = {
        .max_freq_mhz = on ? CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ : 80,
        .min_freq_mhz = on ? CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ : 40,
        .light_sleep_enable = !on,
    };
    esp_pm_configure(&pm);
}

bool low_power_active(void) { return s_active; }

static volatile int s_psave = -1;                // -1 = not read from NVS yet

bool power_saving_enabled(void)
{
    if (s_psave < 0) {
        uint8_t v = 1;                           // default: ON
        nvs_handle_t h;
        if (nvs_open("smartwatch", NVS_READONLY, &h) == ESP_OK) {
            nvs_get_u8(h, "pwr_save", &v);
            nvs_close(h);
        }
        s_psave = v ? 1 : 0;
    }
    return s_psave == 1;
}

void power_saving_set(bool on)
{
    s_psave = on ? 1 : 0;
    nvs_handle_t h;
    if (nvs_open("smartwatch", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "pwr_save", on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    wifi_app_apply_ps();
}

void low_power_enter(void)
{
    if (s_active) return;
    s_active = true;

    // 1) LVGL: no tick timer / no refresh task while nobody can see the screen.
    if (lvgl_port_stop() == ESP_OK) s_lvgl_stopped = true;
    else ESP_LOGW(TAG, "lvgl_port_stop failed (LVGL keeps running)");

    // 2) CPU clock scaling + automatic light sleep between the (slow) button polls.
    esp_pm_config_t pm = {
        .max_freq_mhz = 80,
        .min_freq_mhz = 40,
        .light_sleep_enable = true,
    };
    esp_err_t e = esp_pm_configure(&pm);
    wifi_app_set_deep_sleep(true);   // Wi-Fi radio sleeps longer between beacons
    if (e == ESP_OK) ESP_LOGI(TAG, "low-power mode ON (80/40 MHz, auto light sleep)");
    else ESP_LOGW(TAG, "esp_pm_configure: %s (enable CONFIG_PM_ENABLE + CONFIG_FREERTOS_USE_TICKLESS_IDLE)",
                  esp_err_to_name(e));
}

void low_power_exit(void)
{
    if (!s_active) return;

    esp_pm_config_t pm = {
        .max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .min_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .light_sleep_enable = false,
    };
    esp_pm_configure(&pm);
    s_boost = false;
    wifi_app_set_deep_sleep(false);

    if (s_lvgl_stopped) {
        lvgl_port_resume();
        s_lvgl_stopped = false;
    }
    s_active = false;
    ESP_LOGI(TAG, "low-power mode OFF");
}
