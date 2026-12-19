// File: Smartwatch_OS/main/low_power.c
#include "low_power.h"
#include "notify_dbg.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "esp_lvgl_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "wifi_app.h"
#include "nvs.h"

static const char *TAG = "LOW_POWER";

static volatile bool s_active = false;
static bool s_lvgl_stopped = false;
static volatile bool s_lvgl_frozen = false;
static TaskHandle_t s_lvgl_task = NULL;
static bool s_boost = false;

// lvgl_port_stop() only stops LVGL's tick timer and disables its timers. The esp_lvgl_port task itself keeps looping
// (lock, lv_timer_handler(), a 1-tick vTaskDelay) about 1000 times a second. The battery test log shows it: taskLVGL kept
// using 3.3 % of the CPU for hours with the display off, and both CPU cores left idle ~1020 times per second (rtos0 /
// rtos1 lock counts), so light sleep was cut into 0.5 ms pieces and the chip spent about a third of the time awake.
// Suspending the task for the length of low-power mode removes those wake-ups. The LVGL mutex is taken first so the
// task is never frozen in the middle of a draw or while it holds the lock.
static void lvgl_task_freeze(void)
{
    if (s_lvgl_frozen || !s_lvgl_stopped) return;           // only after the tick timer was stopped (otherwise the tick keeps firing anyway)
    TaskHandle_t h = xTaskGetHandle("taskLVGL");
    if (!h) { ESP_LOGW(TAG, "LVGL task not found, left running"); return; }
    if (!lvgl_port_lock(500)) { ESP_LOGW(TAG, "LVGL lock timeout, task left running"); return; }
    vTaskSuspend(h);
    s_lvgl_task = h;
    s_lvgl_frozen = true;
    lvgl_port_unlock();
}

static void lvgl_task_thaw(void)
{
    if (!s_lvgl_frozen) return;
    s_lvgl_frozen = false;
    vTaskResume(s_lvgl_task);
}

bool low_power_lvgl_suspended(void) { return s_lvgl_frozen; }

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
    lvgl_task_freeze();                          // ... and the LVGL task itself (see above)

    // 2) CPU clock scaling + automatic light sleep between the (slow) button polls.
    esp_pm_config_t pm = {
        .max_freq_mhz = 80,
        .min_freq_mhz = 40,
        .light_sleep_enable = true,
    };
    esp_err_t e = esp_pm_configure(&pm);
    wifi_app_set_deep_sleep(true);   // Wi-Fi radio sleeps longer between beacons
    ndbg("LOWPOWER enter: 80/40 MHz + auto light sleep, esp_pm_configure=%d", (int)e);
    if (e == ESP_OK) ESP_LOGI(TAG, "low-power mode ON (80/40 MHz, auto light sleep, LVGL task %s)",
                              s_lvgl_frozen ? "suspended" : "still running");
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
        lvgl_port_resume();                      // tick timer + LVGL timers back first, then let the task run again
        s_lvgl_stopped = false;
    }
    lvgl_task_thaw();
    s_active = false;
    ESP_LOGI(TAG, "low-power mode OFF");
    ndbg("LOWPOWER exit");
}
