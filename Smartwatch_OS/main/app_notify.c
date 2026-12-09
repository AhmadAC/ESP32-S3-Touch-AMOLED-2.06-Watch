// File: Smartwatch_OS/main/app_notify.c
//
// Notification banner + "Notify" launcher app. See app_notify.h. Uses only Montserrat 14 / 20 (ASCII text:
// ancs_proto_sanitize() has already replaced characters the font cannot draw).
#include "app_notify.h"
#include "apps_hub.h"
#include "ancs_client.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

#define SCR_W      410
#define SCR_H      502
#define BODY_Y     80                 // below the Back / title header drawn by apps_begin()
#define CARD_W     382
#define BANNER_MS  8000

static const lv_color_t COL_BG    = LV_COLOR_MAKE(0x0B, 0x0F, 0x19);
static const lv_color_t COL_CARD  = LV_COLOR_MAKE(0x1A, 0x20, 0x30);
static const lv_color_t COL_GREY  = LV_COLOR_MAKE(0x9A, 0xA5, 0xB8);
static const lv_color_t COL_BODY  = LV_COLOR_MAKE(0xD0, 0xD6, 0xE2);
static const lv_color_t COL_RED   = LV_COLOR_MAKE(0xB3, 0x2D, 0x2D);
static const lv_color_t COL_BTN   = LV_COLOR_MAKE(0x2A, 0x33, 0x42);

static lv_color_t accent_for(const char *appid) {
    static const uint32_t PAL[] = { 0x1E88FF, 0x43A047, 0xF59E0B, 0x8E24AA, 0x00ACC1, 0xE53935, 0x3949AB };
    uint32_t h = 5381;
    for (const char *p = appid; p && *p; p++) h = h * 33u + (uint8_t)*p;
    return lv_color_hex(PAL[h % (sizeof(PAL) / sizeof(PAL[0]))]);
}

static void time_text(const ancs_date_t *d, char *out, size_t cap) {
    time_t t = time(NULL);
    struct tm tm;
    localtime_r(&t, &tm);
    ancs_proto_format_time(d, tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, out, cap);
}

// Flex-friendly button
static lv_obj_t *mkbtn(lv_obj_t *parent, int w, int h, lv_color_t col, const char *text,
                       lv_event_cb_t cb, void *user) {
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, w, h);
    lv_obj_set_style_radius(b, 16, 0);
    lv_obj_set_style_bg_color(b, col, 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_set_style_border_width(b, 0, 0);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_center(l);
    if (cb) lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
    return b;
}

static lv_obj_t *mklabel(lv_obj_t *parent, const char *text, const lv_font_t *font, lv_color_t col, int w, int h) {
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(l, w);
    if (h > 0) lv_obj_set_height(l, h);               // fixed height: the text is cut after that many lines
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, col, 0);
    lv_label_set_text(l, text);
    return l;
}

// "App name ............ 20:41" line
static void head_row(lv_obj_t *parent, const ancs_notif_t *n, int w) {
    lv_obj_t *row = lv_obj_create(parent);
    lv_obj_remove_style_all(row);
    lv_obj_set_size(row, w, 20);
    lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *a = mklabel(row, n->app, &lv_font_montserrat_14, accent_for(n->appid), w - 90, 18);
    lv_obj_align(a, LV_ALIGN_LEFT_MID, 0, 0);
    char t[24];
    time_text(&n->date, t, sizeof(t));
    lv_obj_t *tl = mklabel(row, t, &lv_font_montserrat_14, COL_GREY, 86, 18);
    lv_obj_set_style_text_align(tl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_align(tl, LV_ALIGN_RIGHT_MID, 0, 0);
}

static lv_obj_t *mkcard(lv_obj_t *parent, int w, lv_color_t accent) {
    lv_obj_t *c = lv_obj_create(parent);
    lv_obj_remove_style_all(c);
    lv_obj_set_width(c, w);
    lv_obj_set_height(c, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_color(c, COL_CARD, 0);
    lv_obj_set_style_bg_opa(c, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(c, 20, 0);
    lv_obj_set_style_pad_all(c, 12, 0);
    lv_obj_set_style_pad_row(c, 4, 0);
    lv_obj_set_style_border_width(c, 4, 0);
    lv_obj_set_style_border_side(c, LV_BORDER_SIDE_LEFT, 0);
    lv_obj_set_style_border_color(c, accent, 0);
    lv_obj_set_flex_flow(c, LV_FLEX_FLOW_COLUMN);
    lv_obj_remove_flag(c, LV_OBJ_FLAG_SCROLLABLE);
    return c;
}

// ================================================================================================
// Banner
// ================================================================================================
static lv_obj_t   *s_banner = NULL;
static lv_timer_t *s_banner_timer = NULL;
static uint32_t    s_banner_uid;
static char        s_banner_appid[ANCS_APPID_LEN];

static void open_app(uint32_t uid);

static void banner_close(void) {
    if (s_banner_timer) { lv_timer_delete(s_banner_timer); s_banner_timer = NULL; }
    if (s_banner) { lv_obj_delete_async(s_banner); s_banner = NULL; }
}

static void banner_timer_cb(lv_timer_t *t) { (void)t; banner_close(); }
static void banner_close_cb(lv_event_t *e) { (void)e; banner_close(); }
static void banner_mute_cb(lv_event_t *e) {
    (void)e;
    char id[ANCS_APPID_LEN];
    snprintf(id, sizeof(id), "%s", s_banner_appid);
    banner_close();
    ancs_app_set_muted(id, true);
}
static void banner_open_cb(lv_event_t *e) {
    (void)e;
    uint32_t uid = s_banner_uid;
    banner_close();
    open_app(uid);
}

void notify_ui_banner(const ancs_notif_t *n) {
    if (!n) return;
    banner_close();
    s_banner_uid = n->uid;
    snprintf(s_banner_appid, sizeof(s_banner_appid), "%s", n->appid);

    const int inner = CARD_W - 24 - 4;
    s_banner = mkcard(lv_layer_top(), CARD_W, accent_for(n->appid));
    lv_obj_set_pos(s_banner, (SCR_W - CARD_W) / 2, 44);
    lv_obj_set_style_shadow_width(s_banner, 24, 0);
    lv_obj_set_style_shadow_opa(s_banner, LV_OPA_60, 0);
    lv_obj_set_style_shadow_color(s_banner, lv_color_black(), 0);
    lv_obj_add_flag(s_banner, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_banner, banner_open_cb, LV_EVENT_CLICKED, NULL);

    head_row(s_banner, n, inner);
    const char *title = n->title[0] ? n->title : (n->body[0] ? "" : "(no text)");
    if (title[0]) mklabel(s_banner, title, &lv_font_montserrat_20, lv_color_white(), inner, lv_font_get_line_height(&lv_font_montserrat_20) + 2);
    if (n->body[0]) mklabel(s_banner, n->body, &lv_font_montserrat_14, COL_BODY, inner, 3 * lv_font_get_line_height(&lv_font_montserrat_14));

    lv_obj_t *row = lv_obj_create(s_banner);
    lv_obj_remove_style_all(row);
    lv_obj_set_size(row, inner, 42);
    lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(row, 8, 0);
    lv_obj_set_style_margin_top(row, 6, 0);
    mkbtn(row, (inner - 8) / 2, 42, COL_RED, "Mute app", banner_mute_cb, NULL);
    mkbtn(row, (inner - 8) / 2, 42, COL_BTN, "Close", banner_close_cb, NULL);

    s_banner_timer = lv_timer_create(banner_timer_cb, BANNER_MS, NULL);
    lv_obj_move_foreground(s_banner);
}

// ================================================================================================
// "Notify" app
// ================================================================================================
typedef enum { V_LIST, V_DETAIL, V_APPS } view_t;

static lv_obj_t   *s_body = NULL;
static lv_timer_t *s_tick = NULL;
static view_t      s_view = V_LIST;
static uint32_t    s_detail_uid;
static uint32_t    s_seen_gen;
static ancs_notif_t s_tmp;                                  // scratch (LVGL context only)

static void render(void);

static void on_close(void) {
    if (s_tick) { lv_timer_delete(s_tick); s_tick = NULL; }
    s_body = NULL;
}

static void show(view_t v, uint32_t uid) { s_view = v; s_detail_uid = uid; render(); }

static void to_list_cb(lv_event_t *e) { (void)e; show(V_LIST, 0); }
static void to_apps_cb(lv_event_t *e) { (void)e; show(V_APPS, 0); }
static void clear_cb(lv_event_t *e)   { (void)e; ancs_notif_clear(); render(); }
static void card_cb(lv_event_t *e)    { show(V_DETAIL, (uint32_t)(uintptr_t)lv_event_get_user_data(e)); }
static void delete_cb(lv_event_t *e)  { ancs_notif_delete((uint32_t)(uintptr_t)lv_event_get_user_data(e)); show(V_LIST, 0); }
static void mute_cb(lv_event_t *e) {
    uint32_t uid = (uint32_t)(uintptr_t)lv_event_get_user_data(e);
    if (ancs_notif_find(uid, &s_tmp)) ancs_app_set_muted(s_tmp.appid, !ancs_app_is_muted(s_tmp.appid));
    show(V_LIST, 0);
}
static void switch_cb(lv_event_t *e) {
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    lv_obj_t *sw = lv_event_get_target_obj(e);
    ancs_app_t a;
    if (ancs_app_get(idx, &a)) ancs_app_set_muted(a.appid, !lv_obj_has_state(sw, LV_STATE_CHECKED));
}

static void view_list(void) {
    lv_obj_t *row = lv_obj_create(s_body);
    lv_obj_remove_style_all(row);
    lv_obj_set_size(row, CARD_W, 44);
    lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(row, 8, 0);
    mkbtn(row, (CARD_W - 8) / 2, 44, lv_color_hex(0x3949AB), LV_SYMBOL_SETTINGS " Apps", to_apps_cb, NULL);
    mkbtn(row, (CARD_W - 8) / 2, 44, COL_BTN, LV_SYMBOL_TRASH " Clear", clear_cb, NULL);

    int n = ancs_notif_count();
    if (n == 0) {
        mklabel(s_body,
                "No notifications yet.\n\nTurn Bluetooth on in Settings, pair \"EspWatch\" in iPhone Settings > Bluetooth and switch on "
                "\"Show Notifications\" for it.",
                &lv_font_montserrat_14, COL_GREY, CARD_W, 0);
        return;
    }
    const int inner = CARD_W - 24 - 4;
    for (int i = 0; i < n; i++) {
        if (!ancs_notif_get(i, &s_tmp)) break;
        lv_obj_t *c = mkcard(s_body, CARD_W, accent_for(s_tmp.appid));
        lv_obj_add_flag(c, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(c, card_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)s_tmp.uid);
        head_row(c, &s_tmp, inner);
        if (s_tmp.title[0]) mklabel(c, s_tmp.title, &lv_font_montserrat_20, lv_color_white(), inner, lv_font_get_line_height(&lv_font_montserrat_20) + 2);
        if (s_tmp.body[0]) mklabel(c, s_tmp.body, &lv_font_montserrat_14, COL_BODY, inner, 2 * lv_font_get_line_height(&lv_font_montserrat_14));
    }
}

static void view_detail(void) {
    mkbtn(s_body, 150, 44, COL_BTN, LV_SYMBOL_LEFT " List", to_list_cb, NULL);
    if (!ancs_notif_find(s_detail_uid, &s_tmp)) { mklabel(s_body, "This notification is gone.", &lv_font_montserrat_20, COL_GREY, CARD_W, 0); return; }
    const int inner = CARD_W - 24 - 4;
    lv_obj_t *c = mkcard(s_body, CARD_W, accent_for(s_tmp.appid));
    head_row(c, &s_tmp, inner);
    if (s_tmp.title[0]) mklabel(c, s_tmp.title, &lv_font_montserrat_20, lv_color_white(), inner, 0);
    if (s_tmp.body[0]) mklabel(c, s_tmp.body, &lv_font_montserrat_20, COL_BODY, inner, 0);
    char t[40];
    snprintf(t, sizeof(t), ancs_app_is_muted(s_tmp.appid) ? "Unmute %s" : "Mute %s", s_tmp.app);
    mkbtn(s_body, CARD_W, 48, COL_RED, t, mute_cb, (void *)(uintptr_t)s_tmp.uid);
    mkbtn(s_body, CARD_W, 48, COL_BTN, LV_SYMBOL_TRASH " Delete", delete_cb, (void *)(uintptr_t)s_tmp.uid);
}

static void view_apps(void) {
    mkbtn(s_body, 150, 44, COL_BTN, LV_SYMBOL_LEFT " List", to_list_cb, NULL);
    mklabel(s_body, "Switch off an app to mute it.", &lv_font_montserrat_14, COL_GREY, CARD_W, 0);
    int n = ancs_app_count();
    if (n == 0) {
        mklabel(s_body, "Apps appear here after their first notification.", &lv_font_montserrat_14, COL_GREY, CARD_W, 0);
        return;
    }
    for (int i = 0; i < n; i++) {
        ancs_app_t a;
        if (!ancs_app_get(i, &a)) break;
        lv_obj_t *c = mkcard(s_body, CARD_W, accent_for(a.appid));
        lv_obj_set_height(c, 58);
        lv_obj_set_flex_flow(c, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(c, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        mklabel(c, a.name, &lv_font_montserrat_20, a.muted ? COL_GREY : lv_color_white(), 230, lv_font_get_line_height(&lv_font_montserrat_20) + 2);
        lv_obj_t *sw = lv_switch_create(c);
        lv_obj_set_size(sw, 64, 32);
        if (!a.muted) lv_obj_add_state(sw, LV_STATE_CHECKED);
        lv_obj_add_event_cb(sw, switch_cb, LV_EVENT_VALUE_CHANGED, (void *)(intptr_t)i);
    }
}

static void render(void) {
    if (!s_body) return;
    int32_t keep = lv_obj_get_scroll_y(s_body);
    lv_obj_clean(s_body);
    switch (s_view) {
    case V_DETAIL: view_detail(); break;
    case V_APPS:   view_apps();   break;
    default:       view_list();   break;
    }
    s_seen_gen = ancs_generation();
    lv_obj_update_layout(s_body);
    lv_obj_scroll_to_y(s_body, keep, LV_ANIM_OFF);
}

static void tick_cb(lv_timer_t *t) {
    (void)t;
    lv_obj_t *st = apps_status_label();
    if (st) lv_label_set_text(st, ancs_status());
    if (ancs_generation() != s_seen_gen) render();
}

static void open_app(uint32_t uid) {
    if (apps_active()) apps_close();
    lv_obj_t *root = apps_begin("Notify", lv_color_hex(0xF59E0B), on_close, false);
    if (!root) return;
    s_body = lv_obj_create(root);
    lv_obj_remove_style_all(s_body);
    lv_obj_set_size(s_body, SCR_W, SCR_H - BODY_Y);
    lv_obj_set_pos(s_body, 0, BODY_Y);
    lv_obj_set_scroll_dir(s_body, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(s_body, LV_SCROLLBAR_MODE_OFF);
    lv_obj_add_flag(s_body, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(s_body, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_left(s_body, (SCR_W - CARD_W) / 2, 0);
    lv_obj_set_style_pad_right(s_body, (SCR_W - CARD_W) / 2, 0);
    lv_obj_set_style_pad_bottom(s_body, 60, 0);            // room to scroll the last card clear of the rounded corners
    lv_obj_set_style_pad_row(s_body, 8, 0);
    lv_obj_set_style_bg_color(s_body, COL_BG, 0);
    s_tick = lv_timer_create(tick_cb, 400, NULL);
    s_view = uid ? V_DETAIL : V_LIST;
    s_detail_uid = uid;
    render();
    tick_cb(NULL);
}

void apps_open_notify(lv_event_t *e) {
    (void)e;
    open_app(0);
}
