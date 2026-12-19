// File: Smartwatch_OS/main/main.c
//
// NOTE: camera streaming (Wi-Fi raw / ESP-NOW / BLE) lives entirely in
// camera_recv.c and is started from the Camera app. main.c must NOT initialise
// Wi-Fi/ESP-NOW itself: init_wifi() (wifi_app.c) is the only place that does.
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include <time.h>
#include <sys/time.h>
#include <string.h>

#include "bsp/esp-bsp.h"
#include "ui_app.h"
#include "wifi_app.h"
#include "display_mem.h"
#include "notify_dbg.h"
#include "verbose_log.h"
#include "phone_link.h"
#include "display_brightness.h"
#include "usb_drive.h"
#include "alarms.h"
#include "task_util.h"
#include "sd_card.h"
#include "battery_test.h"

static const char *TAG = "SmartwatchOS";

void app_main(void) {
    // 0. Verbose serial output + crash breadcrumbs from the previous run (see verbose_log.h)
    verbose_log_init();
    vlog_trace(TAG, "app_main: start");

    // 1. Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
      ESP_ERROR_CHECK(nvs_flash_erase());
      ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 1b. USB drive mode. A BOOT click on the home screen restarts the watch with a flag set (see usb_drive.h): this
    //     run then brings up ONLY the display, the SD card and USB mass storage, while the internal heap is still in
    //     one piece, and never returns. Everything below (Wi-Fi, BLE, UI, apps) is skipped on purpose.
    if (usb_drive_boot_requested()) {
        vlog_trace(TAG, "USB drive mode requested: skipping the normal start-up");
        usb_drive_boot_mode_run();   // ends with esp_restart()
    }

    // 1c. Playback / recorder / beeper workers (PSRAM stacks, see task_util.h)
    media_task_init();

    // 2. Init Time (Fallback to PDT)
    time_t now;
    time(&now);
    if (now < 1767225600) {
        struct timeval tv_time = { .tv_sec = 1775688660 };
        settimeofday(&tv_time, NULL);
        ESP_LOGI(TAG, "Initializing to fallback: Jun 8, 2026 15:51:00 PDT");
    }

    // 3. Load Persistent Timezone
    nvs_handle_t my_handle;
    char saved_tz[32] = {0};
    if (nvs_open("smartwatch", NVS_READONLY, &my_handle) == ESP_OK) {
        size_t required_size = sizeof(saved_tz);
        nvs_get_str(my_handle, "wifi_tz", saved_tz, &required_size);
        nvs_close(my_handle);
    }
    if (strlen(saved_tz) > 0) {
        setenv("TZ", saved_tz, 1);
        ESP_LOGI(TAG, "Restored persistent timezone: %s", saved_tz);
    } else {
        setenv("TZ", "PST8PDT,M3.2.0,M11.1.0", 1);
        ESP_LOGI(TAG, "Defaulting to PST8PDT (Los Angeles).");
    }
    tzset();

    // 4. Init Screen and Display Hardware
    ESP_LOGI(TAG, "Initializing Board Support Package...");
    vlog_trace(TAG, "bsp_display_start");
    lv_display_t *disp = bsp_display_start();
    vlog_trace(TAG, "bsp_display_start returned %p", (void *)disp);
    if (disp != NULL) {
        // Give LVGL a draw buffer in internal DMA RAM *now*, while the heap is still in one
        // piece. Without it the panel driver needs a ~41 KB bounce buffer per flush, which
        // stops existing once the SD card / MP3 task / I2S fragment the heap (dropped flushes,
        // frozen picture, artifacts that survive screen off/on). See display_mem.h.
        if (bsp_display_lock(1000)) {
            display_mem_install_draw_buffer(disp);
            bsp_display_unlock();
        } else {
            ESP_LOGW(TAG, "LVGL lock timeout: draw buffer not replaced");
        }
        brightness_init();
        brightness_backlight_on();   // backlight on + the brightness saved from the phone app
    }

    // 5. Build Graphic UI (1000ms timeout prevents hard FreeRTOS mutex crashes on boot)
    vlog_trace(TAG, "build_ui: start");
    bsp_display_lock(1000);
    build_ui();
    bsp_display_unlock();
    vlog_trace(TAG, "build_ui: done");
    vlog_heap(TAG, "after build_ui");

    // Mount the SD card while internal RAM is still free: the driver and FatFs keep their buffers from then on.
    // Without a card this only logs warnings; the apps try again when they are opened.
    sd_card_mount();
    notify_dbg_init();   // notification debug log -> /sdcard/notify_log.txt

    // 6. Delay and start background Wi-Fi (prevents hardware race conditions)
    vTaskDelay(pdMS_TO_TICKS(1000));
    vlog_trace(TAG, "init_wifi: start");
    init_wifi();
    vlog_trace(TAG, "init_wifi: done");
    alarms_init();        // alarm clock timer (needs the time zone set above); the stopwatch needs no init
    phone_link_start();   // BLE GATT server + HTTP API for the phone app
    battery_test_resume();   // a battery test that was running before a reboot carries on
    vlog_trace(TAG, "phone_link_start: done, app_main returning");
}
