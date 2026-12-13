// File: Smartwatch_OS/main/app_battery.c
//
// "Battery" app (launcher tile): battery level now, and the full battery test (battery_test.c).
#include "apps_hub.h"
#include "battery.h"
#include "battery_test.h"
#include "hardware_button.h"
#include "phone_link.h"
#include <stdio.h>

#define COUNTDOWN_S 10

static lv_obj_t   *s_volt = NULL, *s_info = NULL, *s_btn = NULL, *s_btn_lbl = NULL;
static lv_timer_t *s_timer = NULL;
static int         s_countdown = 0;       // seconds until the screen is switched off after Start
static const char *s_problem = NULL;

static void pct_text(char *out, size_t n, int pct) {
    if (pct < 0) snprintf(out, n, "--");
    else         snprintf(out, n, "%d%%", pct);
}

static void refresh(void) {
    if (!s_volt) return;
    battery_test_status_t st;
    battery_test_get(&st);

    float v = axp2101_get_voltage();
    lv_label_set_text_fmt(s_volt, "%d%%  %d.%02d V", battery_percent_shown(), (int)v, (int)(v * 100) % 100);

    char a[8], b[8];
    pct_text(a, sizeof(a), st.sleep_as_is);
    pct_text(b, sizeof(b), st.sleep_bt_off);
    const char *bt = !phone_link_bt_enabled() ? "Bluetooth off" :
                     phone_link_ble_connected() ? "Phone connected" : "Phone NOT connected";

    if (s_problem) {
        lv_label_set_text(s_info, s_problem);
    } else if (s_countdown > 0) {
        lv_label_set_text_fmt(s_info, "Test started.\nScreen off in %d s.\n\nLeave the watch alone\nuntil it is empty.", s_countdown);
    } else if (st.running) {
        lv_label_set_text_fmt(s_info, "TEST%03d running, %d samples\n%s\n%s\nAsleep: %s   BT off: %s\n%s",
                              st.number, st.samples, bt, st.quick_check ? "Quick check (5 min)..." : "Logging every minute",
                              a, b, st.error);
    } else {
        lv_label_set_text_fmt(s_info, "%s\n\n1. Charge to full\n2. Unplug, connect phone\n3. Press Start\n4. Leave it until empty\n%s",
                              bt, st.number ? "Logs: SD card /BATTERY" : "");
    }
    lv_label_set_text(s_btn_lbl, st.running ? "Stop test" : "Start full test");
    lv_obj_set_style_bg_color(s_btn, st.running ? lv_color_hex(0xD32F2F) : lv_color_hex(0x2E7D32), 0);
}

static void tick_cb(lv_timer_t *t) {
    (void)t;
    if (s_countdown > 0 && --s_countdown == 0) {
        refresh();
        screen_set_on(false);
        return;
    }
    refresh();
}

static void btn_cb(lv_event_t *e) {
    (void)e;
    battery_test_status_t st;
    battery_test_get(&st);
    if (st.running) {
        s_countdown = 0;
        s_problem = NULL;
        battery_test_stop();
    } else {
        s_problem = battery_test_start();
        if (!s_problem) s_countdown = COUNTDOWN_S;
    }
    refresh();
}

static void on_close(void) {
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    s_volt = s_info = s_btn = s_btn_lbl = NULL;
    s_countdown = 0;
    s_problem = NULL;
}

void apps_open_battery(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("Battery", lv_color_hex(0x8BC34A), on_close, false);
    if (!root) return;

    s_volt = lv_label_create(root);
    lv_obj_set_style_text_font(s_volt, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(s_volt, lv_color_white(), 0);
    lv_obj_set_width(s_volt, 410);
    lv_obj_set_style_text_align(s_volt, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_volt, 0, 96);

    s_info = lv_label_create(root);
    lv_obj_set_style_text_font(s_info, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_info, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_align(s_info, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_width(s_info, 370);
    lv_obj_set_pos(s_info, 20, 154);

    s_btn = apps_button(root, 40, 390, 330, 74, lv_color_hex(0x2E7D32), "Start full test", &lv_font_montserrat_32);
    s_btn_lbl = lv_obj_get_child(s_btn, 0);
    lv_obj_add_event_cb(s_btn, btn_cb, LV_EVENT_CLICKED, NULL);

    s_timer = lv_timer_create(tick_cb, 1000, NULL);
    refresh();
}
