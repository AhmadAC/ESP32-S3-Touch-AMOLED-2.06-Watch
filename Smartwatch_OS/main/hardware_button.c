// File: Smartwatch_OS/main/hardware_button.c
#include "hardware_button.h"
#include "battery.h"
#include "volume.h"
#include "ui_app.h"
#include "camera_recv.h"
#include "image_viewer.h"
#include "app_dog.h"
#include "video_player.h"
#include "mp3_player.h"
#include "low_power.h"
#include "file_explorer.h"
#include "wifi_app.h"
#include "phone_link.h"
#include "display_brightness.h"
#include "beeper.h"
#include "alarms.h"
#include "apps_hub.h"
#include "usb_drive.h"
#include "usb_console.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "nvs.h"

#define BOOT_BUTTON_PIN  GPIO_NUM_0
static const char *TAG = "HW_BUTTON";

#define POLL_PERIOD_MS    10
#define PWR_POLL_DIV      2
#define DOUBLE_GAP_MS     350
#define LONG_PRESS_MS     800
#define PWR_HOLD_MS       500
#define PWR_SWALLOW_MS    600
#define LOW_POWER_POLL_MS 250        // screen off + low-power mode: the PMU latches a power-key press, BOOT wakes the task by interrupt
#define USB_POLL_MS       40         // ... but with USB power attached the serial console FIFO must still be drained quickly
#define MIN_PRESS_MS      25
#define CHARGE_SCREEN_BRIGHTNESS 25   // % brightness of the charging display (the chosen level is untouched)
#define CHARGE_SCREEN_OFF_PCT    95   // charging display switches itself off from this battery level on
#define CHARGE_SCREEN_REARM_PCT  90   // ... and may come back if the level falls below this while still plugged in

volatile bool is_screen_on = true;

// True when nothing needs the CPU at full speed. NOTE: this used to be mp3_player_playlist_done(), which is
// false when no music was ever played, so a plain screen timeout never reached low-power mode.
static bool deep_idle_ok(void) {
    return !mp3_player_is_playing() && !file_explorer_media_active() &&
           !is_camera_connected() && !camera_is_recording() &&
           get_reboot_timer() < 0 && wifi_app_link_state() != WIFI_LINK_AP &&
           !apps_busy() && !usb_drive_active() &&   // USB drive needs the full clock and a live screen
           !beeper_active() && !alarm_ringing();    // the beep may play with the screen off (Beeping screen: off); an alarm rings
}

typedef enum { GEST_NONE = 0, GEST_CLICK, GEST_DOUBLE, GEST_TRIPLE } gesture_t;

typedef struct {
    uint8_t  clicks;
    uint32_t last_ms;
} click_acc_t;

static void acc_add(click_acc_t *a, uint32_t now) {
    if (a->clicks < 255) a->clicks++;
    a->last_ms = now;
}

static gesture_t acc_poll_n(click_acc_t *a, uint32_t now, bool allow_triple) {
    if (a->clicks == 0 || (uint32_t)(now - a->last_ms) < DOUBLE_GAP_MS) return GEST_NONE;
    uint8_t c = a->clicks;
    a->clicks = 0;
    if (allow_triple && c >= 3) return GEST_TRIPLE;
    return (c >= 2) ? GEST_DOUBLE : GEST_CLICK;
}
static gesture_t acc_poll(click_acc_t *a, uint32_t now) { return acc_poll_n(a, now, false); }

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// "Charging screen" switch (phone app / saved in NVS). On: screen "off" on a charger shows the dimmed charge arc.
// Off: the panel really goes dark on a charger too (and the watch may enter low-power mode while charging).
static volatile bool s_chg_scr = true;

// Set when the charging display was switched off because the battery reached CHARGE_SCREEN_OFF_PCT: it then stays
// off until the cable is pulled, the screen is switched on again, or the level falls below CHARGE_SCREEN_REARM_PCT.
static bool s_chg_full_off = false;

bool charge_screen_enabled(void) { return s_chg_scr; }

void charge_screen_set(bool on) {
    s_chg_scr = on;                                        // button_task applies it within a second if the screen is off
    nvs_handle_t h;
    if (nvs_open("smartwatch", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "chg_scr", on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Charging screen %s", on ? "enabled" : "disabled");
}

void screen_set_on(bool on) {
    if (on == is_screen_on) return;
    is_screen_on = on;
    ui_set_input_enabled(on);
    if (on) {
        s_chg_full_off = false;
        brightness_panel_sleep(false);         // wake the panel BEFORE anything is drawn, or the repaint is lost
        low_power_exit();
        ui_clock_refresh_now();                // LVGL ran no timers while dark: show the CURRENT time before the first lit frame
        ui_charge_screen_show(false);          // the charging display (screen "off" on a charger) goes away
        ui_full_repaint();
        vTaskDelay(pdMS_TO_TICKS(80));
        brightness_backlight_on();
        ui_user_activity();
    } else {
        ui_brightness_screen_hide();
        bool vbus = axp2101_is_vbus_good();
        if (s_chg_scr && vbus && battery_percent_shown() < CHARGE_SCREEN_OFF_PCT) {
            // On a charger the screen is not really dark: show the charge arc, dimmed (AMOLED, at night).
            s_chg_full_off = false;
            ui_charge_screen_show(true);
            brightness_preview(CHARGE_SCREEN_BRIGHTNESS);
        } else {
            // Not on a charger, or already (almost) full: the panel really goes dark.
            s_chg_full_off = (s_chg_scr && vbus);
            brightness_backlight_off();
        }
    }
    ESP_LOGI(TAG, "Display %s", on ? "ON" : "OFF");
    if (on) phone_link_wake();                 // not connected + slow advertising: go back to fast for a while
    phone_link_status_changed();               // phone app: screen on / off
}

// Software shutdown (Settings > Shut down). Runs in its own short task: the screen goes dark first, then the PMU is told
// to cut the power. On battery the watch is then really off (switch on again with a press of the power key). If the PMU
// keeps the rails up (e.g. USB power attached) the code is still running afterwards, so the watch falls back to a plain
// "display off" instead of pretending to be off.
static volatile bool s_shutdown_busy = false;

static void shutdown_task(void *arg) {
    (void)arg;
    ESP_LOGW(TAG, "Shutdown requested -> PMU power off");
    volume_flush();                                // settings changed in the last 1.5 s are still waiting for their flash write
    brightness_flush();
    vTaskDelay(pdMS_TO_TICKS(400));                // let the "Shutting down" label reach the panel
    brightness_backlight_off();
    vTaskDelay(pdMS_TO_TICKS(100));
    if (!axp2101_power_off()) ESP_LOGE(TAG, "PMU power-off command failed");
    vTaskDelay(pdMS_TO_TICKS(2000));               // still alive: the PMU did not cut the supply
    ESP_LOGW(TAG, "Still running after the power-off command (USB power?) -> display off instead");
    screen_set_on(false);
    s_shutdown_busy = false;
    vTaskDelete(NULL);
}

void watch_shutdown(void) {
    if (s_shutdown_busy) return;
    s_shutdown_busy = true;
    if (xTaskCreate(shutdown_task, "shutdown", 3072, NULL, 5, NULL) != pdPASS) {
        s_shutdown_busy = false;                   // no RAM for the task: run the same steps here
        brightness_backlight_off();
        axp2101_power_off();
    }
}

// BOOT-button wake-up for the slow low-power poll. While the screen is off the task sleeps up to LOW_POWER_POLL_MS between
// polls instead of 40 ms (about 25 wake-ups a second kept the CPU from really sleeping). A low level on GPIO0 wakes the
// chip from light sleep and this ISR wakes the task at once, so a short tap is not missed. The interrupt is level
// triggered and switches itself off in the ISR; the task arms it again only while the button is released.
static TaskHandle_t s_btn_task = NULL;
static bool s_boot_armed = false;

static void IRAM_ATTR boot_wake_isr(void *arg) {
    (void)arg;
    gpio_intr_disable(BOOT_BUTTON_PIN);
    BaseType_t hp = pdFALSE;
    if (s_btn_task) vTaskNotifyGiveFromISR(s_btn_task, &hp);
    if (hp) portYIELD_FROM_ISR();
}

static void boot_wake_arm(bool on) {
    if (on == s_boot_armed) return;
    if (on) {
        gpio_set_intr_type(BOOT_BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
        gpio_wakeup_enable(BOOT_BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
        esp_sleep_enable_gpio_wakeup();
        gpio_intr_enable(BOOT_BUTTON_PIN);
    } else {
        gpio_intr_disable(BOOT_BUTTON_PIN);
        gpio_wakeup_disable(BOOT_BUTTON_PIN);
        gpio_set_intr_type(BOOT_BUTTON_PIN, GPIO_INTR_DISABLE);
    }
    s_boot_armed = on;
}

static void button_task(void *pvParameters) {
    (void)pvParameters;
    bool     vbus_cached   = false;       // refreshed once a second while the screen is off
    bool     boot_raw_last = true;
    bool     boot_up       = true;
    uint32_t boot_down_ms  = 0;
    uint32_t boot_click_ms = 0;
    uint8_t  boot_clicks   = 0;
    bool     boot_long_done = false;
    bool     boot_swallow  = false;
    int      vol_before    = 0;
    click_acc_t boot_pic_acc = {0};
    click_acc_t boot_cam_acc = {0};

    click_acc_t pwr_acc = {0};
    uint32_t pwr_ignore_until = 0;
    uint8_t  pwr_div = 0;
    bool     pwr_down = false;
    uint32_t pwr_down_ms = 0;
    bool     pwr_hold_checked = false;
    bool     pwr_hold_done = false;
    uint32_t pwr_swallow_until = 0;
    uint32_t chg_check_ms = 0;
    bool     pwr_swallow_armed = false;

    while (1) {
        uint32_t now = now_ms();

        bool raw = gpio_get_level(BOOT_BUTTON_PIN);
        if (raw == boot_raw_last && raw != boot_up) {
            boot_up = raw;
            if (!boot_up) {
                boot_down_ms = now;
                boot_long_done = false;
                if (alarm_ringing()) {
                    alarm_stop();                   // alarm clock: this press dismisses it
                    boot_swallow = true;
                } else if (beeper_active()) {
                    beeper_stop();                  // find-my-watch alarm: this press only silences it
                    boot_swallow = true;
                } else if (!is_screen_on) {
                    screen_set_on(true);                // same as the power key: just wake, no slide to the clock face
                    boot_swallow = true;
                } else {
                    boot_swallow = false;
                    ui_user_activity();
                }
            } else {
                if (!boot_swallow && !boot_long_done && (now - boot_down_ms) >= MIN_PRESS_MS) {
                    if (usb_drive_active()) {
                        ESP_LOGI(TAG, "BOOT: click -> USB drive off");
                        usb_drive_request_toggle();
                    } else if (ui_is_clock_face()) {
                        // Watch face: BOOT only switches the display off. No USB drive mode, no volume, nothing else,
                        // whether or not USB power is attached.
                        ESP_LOGI(TAG, "BOOT: click on the clock face -> display off");
                        screen_set_on(false);
                    } else if (image_viewer_is_open()) {
                        acc_add(&boot_pic_acc, now);
                    } else if (ui_is_camera_active()) {
                        acc_add(&boot_cam_acc, now);
                    } else if (video_player_is_open()) {
                        ESP_LOGI(TAG, "BOOT: click -> video play / pause");
                        video_player_boot_click();
                    } else if (app_dog_is_open()) {
                        ESP_LOGI(TAG, "BOOT: click -> Dog app: switch drive / gesture screen");
                        app_dog_boot_click();
#if USB_DRIVE_BOOT_CLICK
                    } else if (boot_clicks == 0 && axp2101_is_vbus_good() && ui_is_launcher_home()) {
                        ESP_LOGI(TAG, "BOOT: click with USB power on the home screen -> USB drive on");
                        usb_drive_request_toggle();
#endif
                    } else if (boot_clicks == 0 && !axp2101_is_vbus_good() && ui_is_launcher_home()) {
                        ESP_LOGI(TAG, "BOOT: click on the home screen -> clock face");
                        ui_remote_open("clock");
                    } else if (boot_clicks == 0) {
                        vol_before = volume_get();
                        if (volume_is_muted()) volume_set(vol_before);
                        else                   volume_step(VOLUME_STEP_PCT);
                        boot_clicks = 1;
                        boot_click_ms = now;
                        ui_notify_volume_changed();
                    } else if (boot_clicks == 1) {
                        volume_set(vol_before - VOLUME_STEP_PCT);
                        boot_clicks = 2;
                        boot_click_ms = now;
                        ui_notify_volume_changed();
                    }
                }
                boot_swallow = false;
            }
        }
        boot_raw_last = raw;

        if (boot_clicks && (uint32_t)(now - boot_click_ms) >= DOUBLE_GAP_MS) boot_clicks = 0;

        if (!boot_up && !boot_swallow && !boot_long_done && (now - boot_down_ms) >= LONG_PRESS_MS) {
            boot_long_done = true;
            boot_clicks = 0;
            if (!ui_is_clock_face()) {            // clock face: BOOT never touches the sound
                volume_toggle_mute();
                ui_notify_volume_changed();
            }
        }

        switch (acc_poll(&boot_pic_acc, now)) {
            case GEST_CLICK:
                ESP_LOGI(TAG, "BOOT: single click -> previous picture");
                image_viewer_navigate(-1);
                break;
            case GEST_DOUBLE:
                ESP_LOGI(TAG, "BOOT: double click -> next picture");
                image_viewer_navigate(+1);
                break;
            default:
                break;
        }

        switch (acc_poll(&boot_cam_acc, now)) {
            case GEST_DOUBLE:
                ESP_LOGI(TAG, "BOOT: double click -> toggle MJPEG recording");
                camera_toggle_recording();
                break;
            case GEST_CLICK:
            default:
                break;
        }

        bool pwr_short = false, pwr_long = false;
        if (++pwr_div >= (low_power_active() ? 1 : PWR_POLL_DIV)) {
            pwr_div = 0;
            int ev = axp2101_poll_power_key_events();
            pwr_short = (ev & PWR_KEY_EV_SHORT) != 0;
            pwr_long  = (ev & PWR_KEY_EV_LONG)  != 0;

            bool swallow = pwr_hold_done || (pwr_swallow_armed && (int32_t)(now - pwr_swallow_until) < 0);

            if (ev & PWR_KEY_EV_DOWN) {
                pwr_down = true;
                pwr_down_ms = now;
                pwr_hold_checked = false;
                pwr_hold_done = false;
                if (is_screen_on) ui_user_activity();
            }
            if (ev & PWR_KEY_EV_UP) {
                if (pwr_hold_done) { pwr_swallow_until = now + PWR_SWALLOW_MS; pwr_swallow_armed = true; }
                pwr_down = false;
                pwr_hold_done = false;
            }

            if (pwr_short && !swallow) {
                if (alarm_ringing()) {
                    alarm_stop();                   // alarm clock: this press dismisses it
                    pwr_acc.clicks = 0;
                } else if (beeper_active()) {
                    beeper_stop();                  // find-my-watch alarm: this press only silences it
                    pwr_acc.clicks = 0;
                } else if (!is_screen_on) {
                    screen_set_on(true);
                    pwr_acc.clicks = 0;
                    pwr_ignore_until = now + DOUBLE_GAP_MS;
                } else if (ui_brightness_screen_active()) {
                    ESP_LOGI(TAG, "Power: click on brightness screen -> display off");
                    pwr_acc.clicks = 0;
                    ui_brightness_screen_hide();
                    screen_set_on(false);
                } else if ((int32_t)(now - pwr_ignore_until) >= 0) {
                    acc_add(&pwr_acc, now);
                    ui_user_activity();
                }
            }
        }

        if (pwr_down && (uint32_t)(now - pwr_down_ms) > 15000) { pwr_down = false; pwr_hold_done = false; }
        bool hold_now = pwr_down && !pwr_hold_checked && (uint32_t)(now - pwr_down_ms) >= PWR_HOLD_MS;
        bool hold_fallback = pwr_long && !pwr_hold_done;
        if (hold_now || hold_fallback) {
            pwr_hold_checked = true;
            if (is_screen_on && mp3_player_is_playing()) {
                ESP_LOGI(TAG, "Power: hold -> display off, music keeps playing");
                if (hold_now) {
                    pwr_hold_done = true;
                } else {
                    pwr_swallow_until = now + PWR_SWALLOW_MS;
                    pwr_swallow_armed = true;
                }
                pwr_acc.clicks = 0;
                screen_set_on(false);
            }
        }

        switch (acc_poll_n(&pwr_acc, now, true)) {
            case GEST_CLICK:
                if (ui_is_home_or_clock()) {
                    ESP_LOGI(TAG, "Power: single click on home/clock -> display off");
                    screen_set_on(false);
                } else {
                    ESP_LOGI(TAG, "Power: single click -> back");
                    ui_navigate_back();
                }
                break;
            case GEST_DOUBLE:
                ESP_LOGI(TAG, "Power: double click -> display off");
                screen_set_on(false);
                break;
            case GEST_TRIPLE:
                if (ui_is_clock_face()) {
                    // Watch face: the power key only switches the display on / off (no brightness screen).
                    ESP_LOGI(TAG, "Power: triple click on the clock face -> display off");
                    screen_set_on(false);
                } else {
                    ESP_LOGI(TAG, "Power: triple click -> brightness screen");
                    ui_brightness_screen_show();
                }
                break;
            default:
                break;
        }

        // Screen off: follow the charger. Plugged in -> show the charge arc; unplugged -> really dark.
        if (!is_screen_on && (uint32_t)(now - chg_check_ms) >= 1000) {
            chg_check_ms = now;
            bool vbus = axp2101_is_vbus_good();
            vbus_cached = vbus;
            int  pct  = vbus ? battery_percent_shown() : -1;           // same number as the arc and the top-right icon
            if (!vbus) s_chg_full_off = false;                          // cable pulled: arm again for the next charge
            else if (s_chg_full_off && pct >= 0 && pct < CHARGE_SCREEN_REARM_PCT) s_chg_full_off = false;

            if (vbus && s_chg_scr && ui_charge_screen_active() && pct >= CHARGE_SCREEN_OFF_PCT) {
                // Charging display is up and the battery is 95 % or more: switch it off, the panel goes dark.
                ESP_LOGI(TAG, "Charging screen: battery %d%% >= %d%% -> screen off", pct, CHARGE_SCREEN_OFF_PCT);
                s_chg_full_off = true;
                ui_charge_screen_show(false);
                brightness_backlight_off();
            } else if (vbus && s_chg_scr && !s_chg_full_off && !ui_charge_screen_active()) {
                low_power_exit();
                brightness_panel_sleep(false);          // wake the panel BEFORE drawing, or the charge screen is lost and the
                                                        // old clock frame shows instead (same rule as in screen_set_on)
                ui_charge_screen_show(true);
                ui_full_repaint();
                vTaskDelay(pdMS_TO_TICKS(80));
                brightness_backlight_on();
                brightness_preview(CHARGE_SCREEN_BRIGHTNESS);
            } else if ((!vbus || !s_chg_scr) && ui_charge_screen_active()) {
                ui_charge_screen_show(false);
                brightness_backlight_off();
            }
        }

        if (!is_screen_on && !low_power_active() && power_saving_enabled() && deep_idle_ok() && !phone_link_busy() &&
            !ui_charge_screen_active()) {
            ESP_LOGI(TAG, "Display off and idle -> low-power mode");
            low_power_enter();
        }
        if (low_power_active()) low_power_boost(phone_link_busy() || !deep_idle_ok());

        usb_console_poll(now);          // USB serial REPL (time sync, bootloader): only active with USB power attached
        volume_tick(now);
        if (low_power_active()) {
            bool released = gpio_get_level(BOOT_BUTTON_PIN) && boot_up && boot_raw_last;
            if (!released) {
                boot_wake_arm(false);                                    // button is being pressed: poll fast to debounce / measure it
                vTaskDelay(pdMS_TO_TICKS(POLL_PERIOD_MS));
            } else if (vbus_cached) {
                boot_wake_arm(false);
                vTaskDelay(pdMS_TO_TICKS(USB_POLL_MS));
            } else {
                boot_wake_arm(true);                                     // a press now wakes the chip and this task immediately
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(LOW_POWER_POLL_MS));
            }
        } else {
            boot_wake_arm(false);
            vTaskDelay(pdMS_TO_TICKS(POLL_PERIOD_MS));
        }
    }
}

void init_hardware_button(void) {
    nvs_handle_t nh;
    if (nvs_open("smartwatch", NVS_READONLY, &nh) == ESP_OK) {
        uint8_t v = 1;
        if (nvs_get_u8(nh, "chg_scr", &v) == ESP_OK) s_chg_scr = (v != 0);
        nvs_close(nh);
    }
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BOOT_BUTTON_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    usb_drive_init();
    esp_err_t ie = gpio_install_isr_service(0);                          // may already be installed by the BSP
    if (ie != ESP_OK && ie != ESP_ERR_INVALID_STATE) ESP_LOGW(TAG, "gpio_install_isr_service: %s", esp_err_to_name(ie));
    gpio_isr_handler_add(BOOT_BUTTON_PIN, boot_wake_isr, NULL);
    gpio_intr_disable(BOOT_BUTTON_PIN);
    xTaskCreate(button_task, "button_task", 4608, NULL, 5, &s_btn_task);
}
