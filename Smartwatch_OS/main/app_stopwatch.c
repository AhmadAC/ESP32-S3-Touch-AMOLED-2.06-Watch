// File: Smartwatch_OS/main/app_stopwatch.c
//
// Stopwatch app (launcher tile "Stopwatch"). The time itself lives in alarms.c (sw_*), so the stopwatch keeps running when the
// app is closed or the screen is off, and the phone app can start / stop / lap / reset it too.
#include "apps_hub.h"
#include "alarms.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>

static lv_obj_t   *s_time = NULL, *s_start_lbl = NULL, *s_start_btn = NULL, *s_laps_lbl = NULL;
static lv_timer_t *s_timer = NULL;
static uint32_t    s_shown_ver = 0;
static char        s_laps_txt[SW_LAPS_MAX * 40 + 8];

static void fmt_ms(char *out, size_t n, uint32_t ms) {
    uint32_t cs = (ms / 10) % 100, s = (ms / 1000) % 60, m = (ms / 60000) % 60, h = ms / 3600000;
    if (h) snprintf(out, n, "%u:%02u:%02u.%02u", (unsigned)h, (unsigned)m, (unsigned)s, (unsigned)cs);
    else   snprintf(out, n, "%02u:%02u.%02u", (unsigned)m, (unsigned)s, (unsigned)cs);
}

static void refresh_laps(void) {
    int n = sw_lap_count();
    s_laps_txt[0] = 0;
    if (n == 0) { lv_label_set_text(s_laps_lbl, "No laps yet"); return; }
    size_t pos = 0;
    for (int i = n - 1; i >= 0 && pos + 44 < sizeof(s_laps_txt); i--) {           // newest first
        uint32_t tot = sw_lap_total_ms(i), prev = i ? sw_lap_total_ms(i - 1) : 0;
        char a[20], b[20];
        fmt_ms(a, sizeof(a), tot); fmt_ms(b, sizeof(b), tot - prev);
        pos += (size_t)snprintf(s_laps_txt + pos, sizeof(s_laps_txt) - pos, "#%d  %s   +%s\n", i + 1, a, b);
    }
    lv_label_set_text(s_laps_lbl, s_laps_txt);
}

static void tick_cb(lv_timer_t *t) {
    (void)t;
    if (!s_time) return;
    char b[24];
    fmt_ms(b, sizeof(b), sw_elapsed_ms());
    lv_label_set_text(s_time, b);
    uint32_t v = sw_version();
    if (v != s_shown_ver) {                                    // also changed by the phone app
        s_shown_ver = v;
        bool run = sw_running();
        lv_label_set_text(s_start_lbl, run ? "Stop" : "Start");
        lv_obj_set_style_bg_color(s_start_btn, run ? lv_color_hex(0xD32F2F) : lv_color_hex(0x2E7D32), 0);
        refresh_laps();
    }
}

static void start_cb(lv_event_t *e) { (void)e; if (sw_running()) sw_stop(); else sw_start(); tick_cb(NULL); }
static void lap_cb(lv_event_t *e)   { (void)e; sw_lap(); tick_cb(NULL); }
static void reset_cb(lv_event_t *e) { (void)e; sw_reset(); tick_cb(NULL); }

static void on_close(void) {
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    s_time = s_start_lbl = s_start_btn = s_laps_lbl = NULL;
}

void apps_open_stopwatch(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("Stopwatch", lv_color_hex(0x26C6DA), on_close, false);
    if (!root) return;

    s_time = lv_label_create(root);
    lv_obj_set_style_text_font(s_time, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_time, lv_color_white(), 0);
    lv_obj_set_width(s_time, 410);
    lv_obj_set_style_text_align(s_time, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_time, 0, 96);
    lv_label_set_text(s_time, "00:00.00");

    s_start_btn = apps_button(root, 20, 170, 180, 76, lv_color_hex(0x2E7D32), "Start", &lv_font_montserrat_32);
    s_start_lbl = lv_obj_get_child(s_start_btn, 0);
    lv_obj_add_event_cb(s_start_btn, start_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lap = apps_button(root, 210, 170, 180, 76, lv_color_hex(0x37474F), "Lap", &lv_font_montserrat_32);
    lv_obj_add_event_cb(lap, lap_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *rst = apps_button(root, 20, 256, 370, 50, lv_color_hex(0x2A3342), "Reset", &lv_font_montserrat_20);
    lv_obj_add_event_cb(rst, reset_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *box = lv_obj_create(root);                        // scrollable lap list
    lv_obj_remove_style_all(box);
    lv_obj_set_size(box, 370, 170);
    lv_obj_set_pos(box, 20, 316);
    lv_obj_set_scroll_dir(box, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(box, LV_SCROLLBAR_MODE_OFF);
    lv_obj_add_flag(box, LV_OBJ_FLAG_SCROLLABLE);
    s_laps_lbl = lv_label_create(box);
    lv_obj_set_width(s_laps_lbl, 370);
    lv_obj_set_style_text_font(s_laps_lbl, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_laps_lbl, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_line_space(s_laps_lbl, 6, 0);

    s_shown_ver = 0;
    s_timer = lv_timer_create(tick_cb, 50, NULL);
    tick_cb(NULL);
}
