// File: Smartwatch_OS/main/app_alarm.c
//
// Alarm app (launcher tile "Alarm"): list of alarms with an on/off switch, tap one to edit, "+ Add alarm" for a new one.
// The alarms themselves live in alarms.c; the phone app edits the same list, so the list rebuilds when alarms_version() changes.
#include "apps_hub.h"
#include "alarms.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

static lv_obj_t   *s_content = NULL;
static lv_timer_t *s_timer = NULL;
static uint32_t    s_shown_ver = 0;
static bool        s_editing = false;

// edit state
static alarm_t     s_edit;
static bool        s_edit_new = false;
static lv_obj_t   *s_roll_h, *s_roll_m, *s_day_btn[7];
static const int   DAY_BIT[7] = { 1, 2, 3, 4, 5, 6, 0 };       // chips Mon..Sun -> bit in alarm_t.days (bit0 = Sunday)
static const char *DAY_TXT[7] = { "M", "T", "W", "T", "F", "S", "S" };

static void show_list(void);
static void show_edit(void);

static void async_list(void *u) { (void)u; if (s_content) show_list(); }
static void async_edit(void *u) { (void)u; if (s_content) show_edit(); }

// ---------------------------------------------------------------- list
static void toggle_cb(lv_event_t *e) {
    lv_obj_t *sw = lv_event_get_target_obj(e);
    uint8_t id = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
    alarms_set_enabled(id, lv_obj_has_state(sw, LV_STATE_CHECKED));
    s_shown_ver = alarms_version();                              // our own change: no rebuild
}

static void row_cb(lv_event_t *e) {
    uint8_t id = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
    if (!alarms_get(id, &s_edit)) return;
    s_edit_new = false;
    s_editing = true;
    lv_async_call(async_edit, NULL);
}

static void add_cb(lv_event_t *e) {
    (void)e;
    memset(&s_edit, 0, sizeof(s_edit));
    s_edit.enabled = true; s_edit.hour = 7; s_edit.min = 0;
    s_edit_new = true;
    s_editing = true;
    lv_async_call(async_edit, NULL);
}

static void status_text(void) {
    lv_obj_t *st = apps_status_label();
    if (!st) return;
    char b[24];
    snprintf(b, sizeof(b), "%d / %d", alarms_count(), ALARM_MAX);
    lv_label_set_text(st, b);
}

static void show_list(void) {
    lv_obj_clean(s_content);
    s_editing = false;
    s_shown_ver = alarms_version();
    status_text();

    lv_obj_t *box = lv_obj_create(s_content);
    lv_obj_remove_style_all(box);
    lv_obj_set_size(box, 410, 322);
    lv_obj_set_pos(box, 0, 0);
    lv_obj_set_scroll_dir(box, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(box, LV_SCROLLBAR_MODE_OFF);
    lv_obj_add_flag(box, LV_OBJ_FLAG_SCROLLABLE);

    int n = alarms_count();
    if (n == 0) {
        lv_obj_t *l = lv_label_create(box);
        lv_label_set_text(l, "No alarms.\nTap Add alarm below,\nor add one from the phone app.");
        lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0x9AA5B8), 0);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_width(l, 410);
        lv_obj_set_pos(l, 0, 80);
    }
    for (int i = 0; i < n; i++) {
        alarm_t a;
        if (!alarms_get_at(i, &a)) break;
        lv_obj_t *row = lv_obj_create(box);
        lv_obj_remove_style_all(row);
        lv_obj_set_size(row, 370, 84);
        lv_obj_set_pos(row, 20, i * 92);
        lv_obj_set_style_radius(row, 20, 0);
        lv_obj_set_style_bg_color(row, lv_color_hex(0x1A2231), 0);
        lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(row, lv_color_hex(0x2A3342), LV_STATE_PRESSED);
        lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_event_cb(row, row_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)a.id);

        char tb[8]; snprintf(tb, sizeof(tb), "%02d:%02d", a.hour, a.min);
        lv_obj_t *t = lv_label_create(row);
        lv_label_set_text(t, tb);
        lv_obj_set_style_text_font(t, &lv_font_montserrat_32, 0);
        lv_obj_set_style_text_color(t, a.enabled ? lv_color_white() : lv_color_hex(0x6B7688), 0);
        lv_obj_set_pos(t, 16, 8);

        char dd[40], sub[64];
        alarms_describe_days(a.days, dd, sizeof(dd));
        snprintf(sub, sizeof(sub), "%s%s%s", dd, a.label[0] ? "  -  " : "", a.label);
        lv_obj_t *s = lv_label_create(row);
        lv_label_set_text(s, sub);
        lv_label_set_long_mode(s, LV_LABEL_LONG_DOT);
        lv_obj_set_width(s, 240);
        lv_obj_set_style_text_font(s, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(s, lv_color_hex(0x9AA5B8), 0);
        lv_obj_set_pos(s, 16, 52);

        lv_obj_t *sw = lv_switch_create(row);
        lv_obj_set_size(sw, 70, 38);
        lv_obj_align(sw, LV_ALIGN_RIGHT_MID, -14, 0);
        lv_obj_set_style_bg_color(sw, lv_color_hex(0x00BFA5), LV_PART_INDICATOR | LV_STATE_CHECKED);
        if (a.enabled) lv_obj_add_state(sw, LV_STATE_CHECKED);
        lv_obj_add_event_cb(sw, toggle_cb, LV_EVENT_VALUE_CHANGED, (void *)(uintptr_t)a.id);
    }

    lv_obj_t *add = apps_button(s_content, 20, 334, 370, 60, n >= ALARM_MAX ? lv_color_hex(0x37474F) : lv_color_hex(0x00897B),
                                n >= ALARM_MAX ? "List full" : LV_SYMBOL_PLUS " Add alarm", &lv_font_montserrat_20);
    if (n < ALARM_MAX) lv_obj_add_event_cb(add, add_cb, LV_EVENT_CLICKED, NULL);
}

// ---------------------------------------------------------------- editor
static void day_refresh(int k) {
    bool on = (s_edit.days >> DAY_BIT[k]) & 1;
    lv_obj_set_style_bg_color(s_day_btn[k], on ? lv_color_hex(0x00897B) : lv_color_hex(0x2A3342), 0);
}

static void day_cb(lv_event_t *e) {
    int k = (int)(intptr_t)lv_event_get_user_data(e);
    s_edit.days ^= (uint8_t)(1u << DAY_BIT[k]);
    day_refresh(k);
}

static void cancel_cb(lv_event_t *e) { (void)e; lv_async_call(async_list, NULL); }

static void delete_cb(lv_event_t *e) {
    (void)e;
    alarms_remove(s_edit.id);
    lv_async_call(async_list, NULL);
}

static void save_cb(lv_event_t *e) {
    (void)e;
    s_edit.hour = (uint8_t)lv_roller_get_selected(s_roll_h);
    s_edit.min  = (uint8_t)lv_roller_get_selected(s_roll_m);
    s_edit.enabled = true;                                        // saving an alarm turns it on
    if (s_edit_new) alarms_add(&s_edit); else alarms_update(&s_edit);
    lv_async_call(async_list, NULL);
}

static lv_obj_t *make_roller(lv_obj_t *parent, int x, int count, int sel) {
    static char opts[64 * 3];
    opts[0] = 0; size_t pos = 0;
    for (int i = 0; i < count; i++) pos += (size_t)snprintf(opts + pos, sizeof(opts) - pos, i ? "\n%02d" : "%02d", i);
    lv_obj_t *r = lv_roller_create(parent);
    lv_roller_set_options(r, opts, LV_ROLLER_MODE_INFINITE);
    lv_roller_set_visible_row_count(r, 3);
    lv_obj_set_width(r, 130);
    lv_obj_set_pos(r, x, 0);
    lv_obj_set_style_text_font(r, &lv_font_montserrat_32, 0);
    lv_obj_set_style_bg_color(r, lv_color_hex(0x1A2231), 0);
    lv_obj_set_style_text_color(r, lv_color_hex(0x6B7688), 0);
    lv_obj_set_style_border_width(r, 0, 0);
    lv_obj_set_style_radius(r, 20, 0);
    lv_obj_set_style_bg_color(r, lv_color_hex(0x00897B), LV_PART_SELECTED);
    lv_obj_set_style_text_color(r, lv_color_white(), LV_PART_SELECTED);
    lv_roller_set_selected(r, (uint32_t)sel, LV_ANIM_OFF);
    return r;
}

static void show_edit(void) {
    lv_obj_clean(s_content);
    lv_obj_t *st = apps_status_label();
    if (st) lv_label_set_text(st, s_edit_new ? "New alarm" : "Edit alarm");

    lv_obj_t *rw = lv_obj_create(s_content);                      // holder so the rollers sit at y = 0 of it
    lv_obj_remove_style_all(rw);
    lv_obj_set_size(rw, 410, 130);
    lv_obj_set_pos(rw, 0, 0);
    lv_obj_remove_flag(rw, LV_OBJ_FLAG_SCROLLABLE);
    s_roll_h = make_roller(rw, 50, 24, s_edit.hour);
    s_roll_m = make_roller(rw, 230, 60, s_edit.min);
    lv_obj_t *c = lv_label_create(rw);
    lv_label_set_text(c, ":");
    lv_obj_set_style_text_font(c, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(c, lv_color_white(), 0);
    lv_obj_align(c, LV_ALIGN_CENTER, 0, -4);

    for (int k = 0; k < 7; k++) {
        lv_obj_t *b = apps_button(s_content, 20 + k * 53, 150, 47, 54, lv_color_hex(0x2A3342), DAY_TXT[k], &lv_font_montserrat_20);
        lv_obj_set_style_radius(b, 14, 0);
        lv_obj_add_event_cb(b, day_cb, LV_EVENT_CLICKED, (void *)(intptr_t)k);
        s_day_btn[k] = b;
        day_refresh(k);
    }
    lv_obj_t *h = lv_label_create(s_content);
    lv_label_set_text(h, s_edit.label[0] ? s_edit.label : "No day selected = rings once");
    lv_obj_set_style_text_font(h, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(h, lv_color_hex(0x9AA5B8), 0);
    lv_obj_set_width(h, 370);
    lv_obj_set_style_text_align(h, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(h, 20, 216);

    int bw = s_edit_new ? 180 : 116;
    lv_obj_t *cancel = apps_button(s_content, 20, 262, bw, 64, lv_color_hex(0x37474F), "Cancel", &lv_font_montserrat_20);
    lv_obj_add_event_cb(cancel, cancel_cb, LV_EVENT_CLICKED, NULL);
    if (!s_edit_new) {
        lv_obj_t *del = apps_button(s_content, 20 + bw + 11, 262, bw, 64, lv_color_hex(0xB71C1C), "Delete", &lv_font_montserrat_20);
        lv_obj_add_event_cb(del, delete_cb, LV_EVENT_CLICKED, NULL);
    }
    lv_obj_t *save = apps_button(s_content, s_edit_new ? 210 : 20 + 2 * (bw + 11), 262, s_edit_new ? 180 : bw, 64,
                                 lv_color_hex(0x00897B), "Save", &lv_font_montserrat_20);
    lv_obj_add_event_cb(save, save_cb, LV_EVENT_CLICKED, NULL);
}

// ---------------------------------------------------------------- app
static void tick_cb(lv_timer_t *t) {
    (void)t;
    if (s_content && !s_editing && alarms_version() != s_shown_ver) show_list();   // the phone changed the list
}

static void on_close(void) {
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    s_content = NULL;
    s_editing = false;
}

void apps_open_alarm(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("Alarm", lv_color_hex(0xFFB74D), on_close, false);
    if (!root) return;
    s_content = lv_obj_create(root);
    lv_obj_remove_style_all(s_content);
    lv_obj_set_size(s_content, 410, 410);
    lv_obj_set_pos(s_content, 0, 92);
    lv_obj_remove_flag(s_content, LV_OBJ_FLAG_SCROLLABLE);
    show_list();
    s_timer = lv_timer_create(tick_cb, 500, NULL);
}
