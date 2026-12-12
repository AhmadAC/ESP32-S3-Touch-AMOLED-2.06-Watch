// File: Smartwatch_OS/main/apps_hub.c
#include "apps_hub.h"
#include "robot_link.h"
#include "ui_app.h"
#include "phone_link.h"
#include "esp_log.h"

#define SCR_W 410
#define SCR_H 502

bool app_recorder_busy(void);   // app_recorder.c

static lv_obj_t *s_root = NULL;
static lv_obj_t *s_status = NULL;
static void (*s_on_close)(void) = NULL;
static bool s_keep_awake = false;

static void repaint_cb(lv_timer_t *t) {
    (void)t;
    lv_obj_invalidate(lv_screen_active());
}

static void back_cb(lv_event_t *e) {
    (void)e;
    ESP_LOGI("APPS_HUB", "Back tapped");
    apps_close();
}

bool apps_active(void) { return s_root != NULL; }
bool apps_keep_screen_on(void) { return s_root != NULL && s_keep_awake; }
bool apps_busy(void) { return app_recorder_busy() || robot_link_is_open(); }
lv_obj_t *apps_status_label(void) { return s_status; }

bool apps_back(void) {
    if (!s_root) return false;
    apps_close();
    return true;
}

void apps_close(void) {
    if (!s_root) return;
    lv_obj_t *root = s_root;
    void (*cb)(void) = s_on_close;
    s_root = NULL;
    s_status = NULL;
    s_on_close = NULL;
    s_keep_awake = false;
    ui_app_name_set(NULL);
    phone_link_status_changed();        // phone app: "app" is back to home
    if (cb) cb();                       // the app stops its timers / tasks; it must not touch widgets afterwards
    lv_obj_delete_async(root);
    // the panel driver sometimes drops a flush after a full-screen change: repaint twice
    lv_timer_t *t1 = lv_timer_create(repaint_cb, 150, NULL);
    lv_timer_set_repeat_count(t1, 1);
    lv_timer_t *t2 = lv_timer_create(repaint_cb, 450, NULL);
    lv_timer_set_repeat_count(t2, 1);
}

lv_obj_t *apps_button(lv_obj_t *parent, int x, int y, int w, int h, lv_color_t col,
                      const char *text, const lv_font_t *font) {
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_size(b, w, h);
    lv_obj_set_style_radius(b, 18, 0);
    lv_obj_set_style_bg_color(b, col, 0);
    lv_obj_set_style_bg_color(b, lv_color_lighten(col, LV_OPA_30), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_set_style_border_width(b, 0, 0);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, font ? font : &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_center(l);
    return b;
}

lv_obj_t *apps_begin(const char *title, lv_color_t accent, void (*on_close)(void), bool keep_awake) {
    if (s_root) return NULL;
    s_root = lv_obj_create(lv_screen_active());
    lv_obj_remove_style_all(s_root);
    lv_obj_set_size(s_root, SCR_W, SCR_H);
    lv_obj_set_pos(s_root, 0, 0);
    lv_obj_set_style_bg_color(s_root, lv_color_hex(0x0B0F19), 0);
    lv_obj_set_style_bg_opa(s_root, LV_OPA_COVER, 0);
    lv_obj_add_flag(s_root, LV_OBJ_FLAG_CLICKABLE);       // swallow touches so nothing reaches the tileview below
    lv_obj_remove_flag(s_root, LV_OBJ_FLAG_SCROLLABLE);
    s_on_close = on_close;
    s_keep_awake = keep_awake;
    phone_link_status_changed();        // phone app: an app is open now (name stays "app" unless the phone opened it)

    // The panel corner is rounded and the touch controller is weakest at the edge, so the button sits well
    // inside the corner and has an invisible extra 10 px of touch area around it.
    lv_obj_t *back = apps_button(s_root, 48, 24, 96, 46, lv_color_hex(0x2A3342), LV_SYMBOL_LEFT " Back", &lv_font_montserrat_20);
    lv_obj_set_ext_click_area(back, 10);
    lv_obj_add_event_cb(back, back_cb, LV_EVENT_CLICKED, NULL);

    if (title && title[0]) {                              // an empty title means: no title label
        lv_obj_t *t = lv_label_create(s_root);
        lv_label_set_text(t, title);
        lv_obj_set_style_text_font(t, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(t, accent, 0);
        lv_obj_set_pos(t, 156, 34);
    }

    s_status = lv_label_create(s_root);
    lv_label_set_text(s_status, "");
    lv_obj_set_style_text_font(s_status, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_status, lv_color_hex(0x9AA5B8), 0);
    lv_obj_set_style_text_align(s_status, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_width(s_status, 140);
    lv_obj_set_pos(s_status, 256, 26);
    return s_root;
}
