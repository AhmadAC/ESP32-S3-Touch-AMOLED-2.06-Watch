// File: Smartwatch_OS/main/usb_drive.c
//
// How it works (see usb_drive.h): a BOOT click does not try to start USB inside the running watch, it sets a flag in
// RTC memory and restarts. app_main() sees the flag (usb_drive_boot_requested()) and calls usb_drive_boot_mode_run(),
// which brings up ONLY the display, the SD card and USB mass storage, with the whole internal heap still unfragmented.
// Leaving the mode (BOOT click, tap, cable pulled) restarts again, into the normal firmware.
#include "usb_drive.h"
#include "sd_card.h"
#include "battery.h"
#include "ui_app.h"
#include "display_mem.h"
#include "display_brightness.h"
#include "mp3_player.h"
#include "file_explorer.h"
#include "video_player.h"
#include "image_viewer.h"
#include "camera_recv.h"
#include "apps_hub.h"
#include "phone_link.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bsp/esp-bsp.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "lvgl.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "task_util.h"

#ifdef __cplusplus
extern "C" {
#endif
i2c_master_bus_handle_t bsp_i2c_get_handle(void);
#ifdef __cplusplus
}
#endif

static const char *TAG = "USB_DRIVE";

#define USB_BOOT_MAGIC   0x55534244u      // "USBD"
#define BOOT_BUTTON_PIN  GPIO_NUM_0

// Survives esp_restart() (software reset) but not a power cycle, so a flat battery / reset button always returns to
// the normal watch. usb_drive_boot_mode_run() clears it at once: a crash in USB mode cannot loop.
static RTC_NOINIT_ATTR uint32_t s_boot_magic;

static volatile bool s_toggle_busy = false;    // a toggle is already being handled (quick clicks collapse into one)
static bool s_boot_mode = false;               // running as the USB drive mode firmware (after the restart)
static volatile bool s_exit_req = false;       // screen tapped in USB drive mode

// ---------------------------------------------------------------------------------------------------------------
// Full-screen overlay (LVGL system layer, same technique as the charging screen in ui_app.c)
// ---------------------------------------------------------------------------------------------------------------
static lv_obj_t   *s_root  = NULL;
static lv_obj_t   *s_icon  = NULL;
static lv_obj_t   *s_title = NULL;
static lv_obj_t   *s_sub   = NULL;
static lv_obj_t   *s_hint  = NULL;
static lv_timer_t *s_msg_timer = NULL;

bool usb_drive_active(void) { return sd_card_usb_active(); }

static void overlay_tap_cb(lv_event_t *e) {
    (void)e;
    if (s_boot_mode) { s_exit_req = true; return; }          // tap = same as a BOOT click: leave USB drive mode
    if (sd_card_usb_active()) usb_drive_request_toggle();
}

static lv_obj_t *mk_label(lv_obj_t *parent, const lv_font_t *font, lv_color_t col, int y) {
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, col, 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(l, 340);
    lv_obj_align(l, LV_ALIGN_TOP_MID, 0, y);
    return l;
}

static void msg_timer_cb(lv_timer_t *t) {
    (void)t;
    s_msg_timer = NULL;                    // one-shot: LVGL deletes the timer itself after this call
    if (s_root && !sd_card_usb_active() && !s_boot_mode) {
        lv_obj_delete(s_root);
        s_root = NULL; s_icon = s_title = s_sub = s_hint = NULL;
    }
}

// timed_ms > 0: the overlay removes itself after that many ms (error / info messages, normal firmware only)
static void overlay_show(const char *title, lv_color_t col, const char *sub, const char *hint, uint32_t timed_ms) {
    if (!bsp_display_lock(1000)) return;
    if (s_msg_timer) { lv_timer_delete(s_msg_timer); s_msg_timer = NULL; }
    if (!s_root) {
        s_root = lv_obj_create(lv_layer_sys());
        lv_obj_remove_style_all(s_root);
        lv_obj_set_size(s_root, BSP_LCD_H_RES, BSP_LCD_V_RES);
        lv_obj_set_style_bg_color(s_root, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(s_root, LV_OPA_COVER, 0);
        lv_obj_remove_flag(s_root, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(s_root, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(s_root, overlay_tap_cb, LV_EVENT_CLICKED, NULL);

        s_icon = lv_label_create(s_root);
        lv_label_set_text(s_icon, LV_SYMBOL_USB);
        lv_obj_set_style_text_font(s_icon, &lv_font_montserrat_32, 0);
        lv_obj_align(s_icon, LV_ALIGN_TOP_MID, 0, 90);

        s_title = mk_label(s_root, &lv_font_montserrat_32, lv_color_white(), 150);
        s_sub   = mk_label(s_root, &lv_font_montserrat_20, lv_color_make(200, 200, 205), 215);
        s_hint  = mk_label(s_root, &lv_font_montserrat_14, lv_color_make(140, 140, 150), 380);
    }
    lv_obj_set_style_text_color(s_icon, col, 0);
    lv_label_set_text(s_title, title);
    lv_label_set_text(s_sub, sub ? sub : "");
    lv_label_set_text(s_hint, hint ? hint : "");
    if (timed_ms) {
        s_msg_timer = lv_timer_create(msg_timer_cb, timed_ms, NULL);
        lv_timer_set_repeat_count(s_msg_timer, 1);
    }
    lv_display_trigger_activity(lv_display_get_default());
    bsp_display_unlock();
}

// ---------------------------------------------------------------------------------------------------------------
// Normal firmware: refuse while the card is busy, otherwise restart into USB drive mode
// ---------------------------------------------------------------------------------------------------------------

// Something on the watch is reading / writing the card (or holds files open on it): do not restart under it.
static const char *blocker(void) {
    if (mp3_player_is_playing())      return "Stop the music first";
    if (file_explorer_media_active()) return "Stop the playing file first";
    if (video_player_is_open())       return "Close the video player first";
    if (image_viewer_is_open())       return "Close the picture viewer first";
    if (camera_is_recording())        return "Stop the camera recording first";
    if (is_camera_connected())        return "Disconnect the camera first";
    if (apps_busy())                  return "Close the running app first";
    if (phone_link_busy())            return "A phone transfer is running";
    return NULL;
}

static void do_toggle(void) {
    if (s_boot_mode) return;                 // USB drive mode has its own exit handling

    const char *why = blocker();
    if (why) {
        ESP_LOGW(TAG, "USB drive refused: %s", why);
        overlay_show("USB drive", lv_color_make(255, 150, 0), why, NULL, 2500);
        return;
    }

    ESP_LOGI(TAG, "USB drive ON: restarting into USB drive mode (internal heap: free %u, largest %u)",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    overlay_show("USB drive", lv_color_make(255, 190, 0), "Restarting into USB drive mode...",
                 "The watch comes back by itself when you click BOOT, tap the screen or unplug the cable.", 0);
    vTaskDelay(pdMS_TO_TICKS(900));          // let the overlay render and the log drain
    s_boot_magic = USB_BOOT_MAGIC;
    esp_restart();
}

// The toggle used to run in a task that lived for ever and kept a 6 KB stack of INTERNAL RAM reserved, RAM that the
// picture viewer, video, wav and mp3 tasks then missed ("Out of memory"). The task is now created per click and is
// gone again as soon as it has refused / restarted. If even that does not fit, the toggle runs in the caller.
static void toggle_task(void *arg) {
    (void)arg;
    do_toggle();                                   // restarts the watch, or returns when it refused
    s_toggle_busy = false;
    vTaskDelete(NULL);
}

void usb_drive_request_toggle(void) {
    if (s_toggle_busy) return;                     // several quick clicks collapse into one toggle
    s_toggle_busy = true;
    if (task_create_retry(toggle_task, "usb_toggle", 6144, NULL, 4, NULL, 3) != pdPASS) {
        do_toggle();
        s_toggle_busy = false;
    }
}

void usb_drive_init(void) {
    // Nothing to start any more (no permanent worker task); kept so init_hardware_button() needs no change.
}

// ---------------------------------------------------------------------------------------------------------------
// USB drive mode (the restarted, minimal firmware)
// ---------------------------------------------------------------------------------------------------------------
bool usb_drive_boot_requested(void) {
    return esp_reset_reason() == ESP_RST_SW && s_boot_magic == USB_BOOT_MAGIC;
}

static void leave_usb_mode(const char *why) {
    ESP_LOGI(TAG, "leaving USB drive mode: %s", why);
    overlay_show("Back to the watch", lv_color_make(255, 190, 0), "Restarting...", NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}

void usb_drive_boot_mode_run(void) {
    s_boot_mode = true;
    s_boot_magic = 0;                        // one-shot: any reset from here on returns to the normal watch
    ESP_LOGI(TAG, "USB drive mode: minimal system (no Wi-Fi, BLE, apps). Internal heap: free %u, largest %u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));

    // Display first, so every later step can show its result on the screen (the serial console is gone once USB
    // switches to the mass-storage device).
    lv_display_t *disp = bsp_display_start();
    if (disp != NULL) {
        if (bsp_display_lock(1000)) {
            display_mem_install_draw_buffer(disp);
            bsp_display_unlock();
        }
        brightness_init();
        brightness_backlight_on();
    }

    // Power chip: only used to notice that the cable was pulled.
    bool pmu_ok = false;
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (bus) pmu_ok = axp2101_init_pmu(bus);

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BOOT_BUTTON_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    overlay_show("USB drive", lv_color_make(255, 190, 0), "Preparing the SD card...", NULL, 0);

    if (!sd_card_usb_acquire()) {
        ESP_LOGE(TAG, "USB drive mode failed (internal heap: free %u, largest %u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        overlay_show("USB drive failed", lv_color_make(255, 50, 50), "No SD card, or USB could not start.",
                     "Returning to the watch...", 0);
        vTaskDelay(pdMS_TO_TICKS(3500));
        esp_restart();
    }

    overlay_show("USB drive", lv_color_make(0, 160, 255), "The SD card is on the computer.",
                 "Eject it on the PC first, then click BOOT (or tap the screen) to go back to the watch.", 0);

    const TickType_t t0 = xTaskGetTickCount();
    int vbus_lost = 0;
    TickType_t last_vbus_check = t0;
    bool down = false;
    TickType_t down_at = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(30));
        TickType_t now = xTaskGetTickCount();

        if (s_exit_req) { leave_usb_mode("screen tapped"); }

        // BOOT click (on release). The first 1.5 s are ignored: the click that started this mode may still be bouncing.
        bool pressed = (gpio_get_level(BOOT_BUTTON_PIN) == 0);
        if (pressed && !down) { down = true; down_at = now; }
        else if (!pressed && down) {
            down = false;
            if ((now - t0) > pdMS_TO_TICKS(1500) && (now - down_at) >= pdMS_TO_TICKS(40)) {
                leave_usb_mode("BOOT click");
            }
        }

        // Cable pulled: nobody can be reading the card any more. Two checks in a row, 1 s apart.
        if (pmu_ok && (now - last_vbus_check) >= pdMS_TO_TICKS(1000)) {
            last_vbus_check = now;
            if (!axp2101_is_vbus_good()) {
                if (++vbus_lost >= 2) leave_usb_mode("USB cable removed");
            } else {
                vbus_lost = 0;
            }
        }
    }
}
