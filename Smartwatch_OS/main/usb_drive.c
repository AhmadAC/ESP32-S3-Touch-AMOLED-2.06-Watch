// File: Smartwatch_OS/main/usb_drive.c
#include "usb_drive.h"
#include "sd_card.h"
#include "battery.h"
#include "ui_app.h"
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
#include "lvgl.h"
#include "esp_log.h"

static const char *TAG = "USB_DRIVE";

static TaskHandle_t s_task = NULL;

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
    if (sd_card_usb_active()) usb_drive_request_toggle();   // tap = same as BOOT click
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

static void overlay_delete_locked(void) {
    if (s_msg_timer) { lv_timer_delete(s_msg_timer); s_msg_timer = NULL; }
    if (s_root) { lv_obj_delete(s_root); s_root = NULL; s_icon = s_title = s_sub = s_hint = NULL; }
}

static void msg_timer_cb(lv_timer_t *t) {
    (void)t;
    s_msg_timer = NULL;                    // one-shot: LVGL deletes the timer itself after this call
    if (s_root && !sd_card_usb_active()) {
        lv_obj_delete(s_root);
        s_root = NULL; s_icon = s_title = s_sub = s_hint = NULL;
    }
}

// timed_ms > 0: the overlay removes itself after that many ms (error / info messages)
static void overlay_show(const char *title, lv_color_t col, const char *sub, const char *hint, uint32_t timed_ms) {
    if (!bsp_display_lock(1000)) return;
    if (s_msg_timer) { lv_timer_delete(s_msg_timer); s_msg_timer = NULL; }
    if (!s_root) {
        s_root = lv_obj_create(lv_layer_sys());
        lv_obj_remove_style_all(s_root);
        lv_obj_set_size(s_root, LCD_H_RES, LCD_V_RES);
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

static void overlay_hide(void) {
    if (!bsp_display_lock(1000)) return;
    overlay_delete_locked();
    bsp_display_unlock();
}

// ---------------------------------------------------------------------------------------------------------------
// Hand-over
// ---------------------------------------------------------------------------------------------------------------

// Something on the watch is reading / writing the card (or holds files open on it): do not pull it away.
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
    if (sd_card_usb_active()) {
        ESP_LOGI(TAG, "USB drive OFF: taking the SD card back");
        overlay_show("Switching", lv_color_make(255, 190, 0), "Giving the SD card back to the watch...", NULL, 0);
        if (sd_card_usb_release()) {
            overlay_show("SD card back", lv_color_make(0, 220, 90), "The watch has the card again.", NULL, 1800);
        } else {
            // Could not remount (card removed / filesystem unreadable). The card stays away from the PC either way.
            overlay_show("No SD card", lv_color_make(255, 50, 50), "Could not mount the card on the watch.",
                         "Check the card, then click BOOT to try the USB drive again.", 3500);
        }
        return;
    }

    const char *why = blocker();
    if (why) {
        ESP_LOGW(TAG, "USB drive refused: %s", why);
        overlay_show("USB drive", lv_color_make(255, 150, 0), why, NULL, 2500);
        return;
    }

    ESP_LOGI(TAG, "USB drive ON: handing the SD card to the computer");
    overlay_show("USB drive", lv_color_make(255, 190, 0), "Preparing the SD card...", NULL, 0);
    if (sd_card_usb_acquire()) {
        overlay_show("USB drive", lv_color_make(0, 160, 255), "The SD card is on the computer.",
                     "Eject it on the PC first, then click BOOT (or tap) to give it back.", 0);
    } else {
        overlay_show("USB drive failed", lv_color_make(255, 50, 50), "No SD card, or USB could not start.",
                     "See the serial log (tags SD_CARD / USB_DRIVE).", 3500);
    }
}

static void worker(void *arg) {
    (void)arg;
    for (;;) {
        // clears the count: several quick clicks collapse into one toggle
        uint32_t n = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
        if (n) { do_toggle(); continue; }

        if (sd_card_usb_active()) {
            ui_user_activity();                         // keep the screen on while the drive is shown
            if (!axp2101_is_vbus_good()) {              // cable pulled: nobody can be reading the card any more
                ESP_LOGI(TAG, "USB cable removed: taking the SD card back");
                do_toggle();
            }
        }
    }
}

void usb_drive_request_toggle(void) {
    if (s_task) xTaskNotifyGive(s_task);
}

void usb_drive_init(void) {
    if (s_task) return;
    xTaskCreate(worker, "usb_drive", 6144, NULL, 4, &s_task);
}
