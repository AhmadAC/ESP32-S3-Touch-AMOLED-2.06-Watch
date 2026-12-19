// File: Smartwatch_OS/main/launcher_icons.c
//
// Native vector-style home screen. Each app is a rounded tile with a glyph
// composed of LVGL primitives, so it always renders (no image assets needed).
#include "launcher_icons.h"
#include "apps_hub.h"     // apps_open_notify / dog / alarm / stopwatch (those icons are wired here, so the call signature stays unchanged)
#include "dog_icon.h"     // cobot.svg rendered as an image
#include "servo_icon.h"   // SG90 servo artwork (tools/servo_icon.svg)
#include <stddef.h>

// 3 x 3 grid per page (9 apps; 13 apps = 2 pages), icons are drawn for a 130 px tile and scaled down to ICON_SIZE.
#define ICON_SIZE    100
#define ICON_DESIGN  130     // size the glyph code below was written for
#define ICON_RADIUS  28
#define GRID_COLS    3
#define GRID_ROWS    3
#define MARGIN_X     27      // 27 + 3 * 100 + 2 * 28 + 27 = 410 px panel width
#define GAP_X        28
#define GRID_TOP     66      // leaves room for the battery / Wi-Fi status line at the top
#define ROW_PITCH    140     // icon 100 + label gap + label, 3 rows end at 66 + 2 * 140 + 130 = 476 < 502
#define LABEL_GAP    6
#define PANEL_W      410
#define PANEL_H      502

// Page switching (own code instead of LVGL's scroll snap, which jumped without an animation and let the list
// scroll past the last page into black): the page follows the finger, and on release it glides to the nearest page.
#define PAGE_ANIM_MS   320    // length of the glide to the next / previous page
#define SWIPE_MIN_PX   110    // a slow drag must go this far to change the page ...
#define FLICK_MIN_PX   28     // ... a quick flick only this far
#define FLICK_MAX_MS   350    // "quick" = the drag lasted at most this long

// Scales a design coordinate (130 px tile) to the real tile size, rounding away from zero.
static int sc(int v) { return (v * ICON_SIZE + (v >= 0 ? ICON_DESIGN / 2 : -ICON_DESIGN / 2)) / ICON_DESIGN; }
static int scp(int v) { int r = sc(v); return (v > 0 && r < 1) ? 1 : r; }          // sizes never collapse to 0

// Filled rounded rectangle / circle (use LV_RADIUS_CIRCLE for a disc).
static lv_obj_t * shape(lv_obj_t * parent, int w, int h, int radius, lv_color_t color,
                        int dx, int dy) {
    lv_obj_t * o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_size(o, scp(w), scp(h));
    lv_obj_set_style_radius(o, radius == LV_RADIUS_CIRCLE ? LV_RADIUS_CIRCLE : sc(radius), 0);
    lv_obj_set_style_bg_color(o, color, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(o, LV_ALIGN_CENTER, sc(dx), sc(dy));
    return o;
}

// Circle with a coloured outline; `fill` may be LV_OPA_TRANSP for a pure ring.
static lv_obj_t * ring(lv_obj_t * parent, int d, int thickness, lv_color_t line,
                       lv_color_t fill, lv_opa_t fill_opa, int dx, int dy) {
    lv_obj_t * o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_size(o, scp(d), scp(d));
    lv_obj_set_style_radius(o, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(o, fill, 0);
    lv_obj_set_style_bg_opa(o, fill_opa, 0);
    lv_obj_set_style_border_width(o, scp(thickness) < 2 ? 2 : scp(thickness), 0);
    lv_obj_set_style_border_color(o, line, 0);
    lv_obj_set_style_border_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_border_side(o, LV_BORDER_SIDE_FULL, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(o, LV_ALIGN_CENTER, sc(dx), sc(dy));
    return o;
}

// ---- glyphs (all drawn relative to the centre of the tile) -----------------

static void glyph_clock(lv_obj_t * t, lv_color_t tile_col) {
    (void)tile_col;
    lv_color_t w = lv_color_white();
    ring(t, 80, 7, w, w, LV_OPA_TRANSP, 0, 0);
    shape(t, 6, 24, 3, w, 0, -12);                        // minute hand (up)
    shape(t, 20, 6, 3, w, 10, 0);                         // hour hand (right)
    shape(t, 12, 12, LV_RADIUS_CIRCLE, w, 0, 0);          // hub
}

static void glyph_camera(lv_obj_t * t, lv_color_t tile_col) {
    lv_color_t w = lv_color_white();
    shape(t, 32, 14, 5, w, -18, -28);                     // viewfinder bump
    shape(t, 88, 62, 14, w, 0, 6);                        // body
    shape(t, 40, 40, LV_RADIUS_CIRCLE, tile_col, 0, 6);   // lens recess
    shape(t, 22, 22, LV_RADIUS_CIRCLE, w, 0, 6);          // lens
    shape(t, 8, 8, LV_RADIUS_CIRCLE, tile_col, 30, -12);  // flash
}

static void glyph_settings(lv_obj_t * t, lv_color_t tile_col) {
    lv_color_t w = lv_color_white();
    static const int ys[3] = { -26, 0, 26 };
    static const int kx[3] = { -16, 18, -2 };
    for (int i = 0; i < 3; i++) {
        shape(t, 74, 7, 3, w, 0, ys[i]);                  // slider track
        ring(t, 22, 5, w, tile_col, LV_OPA_COVER, kx[i], ys[i]);   // slider knob
    }
}

static void glyph_files(lv_obj_t * t, lv_color_t tile_col) {
    lv_color_t w = lv_color_white();
    shape(t, 38, 18, 6, lv_color_hex(0xFFE082), -24, -26);  // folder tab
    shape(t, 88, 60, 12, w, 0, 8);                          // folder body
    shape(t, 46, 6, 3, tile_col, 0, 8);                     // label stripe
}

static void glyph_recorder(lv_obj_t * t, lv_color_t tile_col) {
    lv_color_t w = lv_color_white();
    ring(t, 64, 6, w, w, LV_OPA_TRANSP, 0, 4);              // the "U" holder
    shape(t, 84, 30, 0, tile_col, 0, -22);                  // hide the upper half of the ring
    shape(t, 30, 50, 15, w, 0, -12);                        // capsule
    shape(t, 6, 12, 3, w, 0, 40);                           // stem
    shape(t, 34, 6, 3, w, 0, 48);                           // base
}

static void glyph_hand(lv_obj_t * t, lv_color_t tile_col) {
    (void)tile_col;
    lv_color_t w = lv_color_white();
    shape(t, 12, 30, 6, w, -22, -22);                       // fingers
    shape(t, 12, 38, 6, w, -7, -27);
    shape(t, 12, 36, 6, w, 8, -26);
    shape(t, 12, 28, 6, w, 23, -20);
    shape(t, 62, 44, 14, w, 0, 16);                         // palm
    shape(t, 12, 28, 6, w, -34, 6);                         // thumb
}

static void glyph_car(lv_obj_t * t, lv_color_t tile_col) {
    lv_color_t w = lv_color_white();
    shape(t, 56, 26, 10, w, 0, -16);                        // cabin
    shape(t, 96, 32, 10, w, 0, 6);                          // body
    shape(t, 18, 12, 4, tile_col, 0, -16);                  // window
    ring(t, 30, 7, w, tile_col, LV_OPA_COVER, -26, 24);     // wheels
    ring(t, 30, 7, w, tile_col, LV_OPA_COVER, 26, 24);
}

static void glyph_servo(lv_obj_t * t, lv_color_t tile_col) {
    (void)tile_col;
    lv_obj_t * img = lv_image_create(t);
    lv_image_set_src(img, &servo_icon);
    lv_obj_remove_flag(img, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);   // taps go to the tile
    lv_image_set_scale(img, 256 * ICON_SIZE / ICON_DESIGN);   // artwork is sized for the 130 px tile
    lv_obj_align(img, LV_ALIGN_CENTER, 0, 0);
}

static void glyph_notify(lv_obj_t * t, lv_color_t tile_col) {
    lv_color_t w = lv_color_white();
    shape(t, 62, 52, 26, w, 0, -8);                         // bell dome
    shape(t, 80, 12, 6, w, 0, 14);                          // bell rim
    shape(t, 16, 16, LV_RADIUS_CIRCLE, w, 0, 30);           // clapper
    shape(t, 10, 12, 5, w, 0, -38);                         // top knob
    ring(t, 22, 5, w, lv_color_hex(0xFF3B30), LV_OPA_COVER, 26, -26);   // badge
    (void)tile_col;
}

static void glyph_stopwatch(lv_obj_t * t, lv_color_t tile_col) {
    lv_color_t w = lv_color_white();
    shape(t, 18, 10, 3, w, 0, -44);                         // crown button
    ring(t, 78, 7, w, w, LV_OPA_TRANSP, 0, 6);              // case
    shape(t, 6, 26, 3, w, 0, -4);                           // hand
    shape(t, 12, 12, LV_RADIUS_CIRCLE, w, 0, 6);            // hub
    shape(t, 10, 6, 3, w, 36, -30);                         // side button
    (void)tile_col;
}

static void glyph_alarm(lv_obj_t * t, lv_color_t tile_col) {
    lv_color_t w = lv_color_white();
    ring(t, 76, 7, w, w, LV_OPA_TRANSP, 0, 6);              // face
    shape(t, 6, 22, 3, w, 0, -2);                           // minute hand
    shape(t, 18, 6, 3, w, 8, 6);                            // hour hand
    ring(t, 26, 7, w, tile_col, LV_OPA_COVER, -34, -30);    // bells
    ring(t, 26, 7, w, tile_col, LV_OPA_COVER, 34, -30);
}

static void glyph_battery(lv_obj_t * t, lv_color_t tile_col) {
    lv_color_t w = lv_color_white();
    shape(t, 46, 76, 10, w, 0, 4);                          // body
    shape(t, 22, 10, 3, w, 0, -38);                         // terminal
    shape(t, 30, 36, 4, tile_col, 0, -10);                  // empty part; the white below is the charge
}

// The Dog tile is the one exception to "plain LVGL shapes": it shows the cobot.svg artwork as an image (dog_icon.c).
static void glyph_dog(lv_obj_t * t, lv_color_t tile_col) {
    (void)tile_col;
    lv_obj_t * img = lv_image_create(t);
    lv_image_set_src(img, &dog_icon);
    lv_obj_remove_flag(img, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);   // taps go to the tile
    lv_image_set_scale(img, 256 * ICON_SIZE / ICON_DESIGN);
    lv_obj_align(img, LV_ALIGN_CENTER, 0, 2);
}

// ---- tile + label -----------------------------------------------------------

static void make_app(lv_obj_t * parent, int x, int y, lv_color_t col, const char * name,
                     void (*glyph)(lv_obj_t *, lv_color_t), launcher_cb_t cb) {
    lv_obj_t * t = lv_obj_create(parent);
    lv_obj_remove_style_all(t);
    lv_obj_set_size(t, ICON_SIZE, ICON_SIZE);
    lv_obj_set_pos(t, x, y);
    lv_obj_set_style_radius(t, ICON_RADIUS, 0);
    lv_obj_set_style_bg_color(t, col, 0);
    lv_obj_set_style_bg_opa(t, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(t, lv_color_darken(col, LV_OPA_30), LV_STATE_PRESSED);
    lv_obj_add_flag(t, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(t, LV_OBJ_FLAG_SCROLLABLE);   // lets swipes pass through to the tileview
    glyph(t, col);
    if (cb) lv_obj_add_event_cb(t, cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t * lbl = lv_label_create(parent);
    lv_obj_set_width(lbl, ICON_SIZE + GAP_X);                // a little wider than the tile so "Stopwatch" fits
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
    lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(lbl, name);
    lv_obj_set_pos(lbl, x - GAP_X / 2, y + ICON_SIZE + LABEL_GAP);
}

// ---- page paging -----------------------------------------------------------

static int s_pages = 1;          // number of pages (rounded up from the app count: 13 apps -> 2 pages)
static int s_start_page = 0;     // page the current drag started on
static uint32_t s_start_tick = 0;

static void page_anim_exec(void * obj, int32_t v) {
    lv_obj_scroll_to_y((lv_obj_t *)obj, v, LV_ANIM_OFF);
}

// Glides the grid to page `idx` (clamped to the existing pages).
static void page_go(lv_obj_t * page, int idx) {
    if (idx < 0) idx = 0;
    if (idx > s_pages - 1) idx = s_pages - 1;
    lv_anim_delete(page, page_anim_exec);
    int32_t from = lv_obj_get_scroll_y(page);
    int32_t to = idx * PANEL_H;
    if (from == to) return;
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, page);
    lv_anim_set_exec_cb(&a, page_anim_exec);
    lv_anim_set_values(&a, from, to);
    lv_anim_set_duration(&a, PAGE_ANIM_MS);
    lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
    lv_anim_start(&a);
}

static void page_event_cb(lv_event_t * e) {
    lv_obj_t * page = lv_event_get_target_obj(e);
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_SCROLL_BEGIN) {
        lv_anim_delete(page, page_anim_exec);                       // a new touch takes over from a running glide
        s_start_page = (lv_obj_get_scroll_y(page) + PANEL_H / 2) / PANEL_H;
        s_start_tick = lv_tick_get();
    } else if (code == LV_EVENT_SCROLL_END) {
        int32_t dy = lv_obj_get_scroll_y(page) - s_start_page * PANEL_H;   // > 0: finger moved up, content went up
        uint32_t dt = lv_tick_elaps(s_start_tick);
        int target = s_start_page;
        if (dy >= SWIPE_MIN_PX || (dy >= FLICK_MIN_PX && dt <= FLICK_MAX_MS))        target++;
        else if (dy <= -SWIPE_MIN_PX || (dy <= -FLICK_MIN_PX && dt <= FLICK_MAX_MS)) target--;
        page_go(page, target);
    }
}

void launcher_icons_create(lv_obj_t * parent,
                           launcher_cb_t on_clock,
                           launcher_cb_t on_camera,
                           launcher_cb_t on_settings,
                           launcher_cb_t on_files,
                           launcher_cb_t on_recorder,
                           launcher_cb_t on_hand,
                           launcher_cb_t on_car,
                           launcher_cb_t on_servo) {
    // Scrolling page: vertical swipes move the grid, horizontal swipes still reach the tileview.
    lv_obj_t * page = lv_obj_create(parent);
    lv_obj_remove_style_all(page);
    lv_obj_set_size(page, PANEL_W, PANEL_H);
    lv_obj_set_pos(page, 0, 0);
    lv_obj_set_scroll_dir(page, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(page, LV_SCROLLBAR_MODE_OFF);
    lv_obj_add_flag(page, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(page, LV_OBJ_FLAG_SCROLL_ELASTIC);     // no rubber-band: the list cannot be pulled past the first / last page
    lv_obj_remove_flag(page, LV_OBJ_FLAG_SCROLL_MOMENTUM);    // no free fling: the release always settles on exactly one page
    lv_obj_add_event_cb(page, page_event_cb, LV_EVENT_SCROLL_BEGIN, NULL);
    lv_obj_add_event_cb(page, page_event_cb, LV_EVENT_SCROLL_END, NULL);

    typedef struct { uint32_t col; const char * name; void (*glyph)(lv_obj_t *, lv_color_t); launcher_cb_t cb; } app_def_t;
    const app_def_t apps[] = {
        { 0x1E88FF, "Clock",     glyph_clock,     on_clock },
        { 0xE53935, "Camera",    glyph_camera,    on_camera },
        { 0x6D7B8D, "Settings",  glyph_settings,  on_settings },
        { 0xF59E0B, "Files",     glyph_files,     on_files },
        { 0x8E24AA, "Recorder",  glyph_recorder,  on_recorder },
        { 0x00897B, "Hand",      glyph_hand,      on_hand },
        { 0x3949AB, "Car",       glyph_car,       on_car },
        { 0x1E293B, "Servo",     glyph_servo,     on_servo },
        { 0xFB8C00, "Notify",    glyph_notify,    apps_open_notify },
        { 0x1E293B, "Dog",       glyph_dog,       apps_open_dog },
        { 0x26A69A, "Stopwatch", glyph_stopwatch, apps_open_stopwatch },
        { 0xFFA000, "Alarm",     glyph_alarm,     apps_open_alarm },
        { 0x43A047, "Battery",   glyph_battery,   apps_open_battery },
    };
    const int n = (int)(sizeof(apps) / sizeof(apps[0]));
    const int per_page = GRID_COLS * GRID_ROWS;
    const int pages = (n + per_page - 1) / per_page;
    s_pages = pages;

    for (int i = 0; i < n; i++) {
        int pg = i / per_page, slot = i % per_page;
        int x = MARGIN_X + (slot % GRID_COLS) * (ICON_SIZE + GAP_X);
        int y = pg * PANEL_H + GRID_TOP + (slot / GRID_COLS) * ROW_PITCH;
        make_app(page, x, y, lv_color_hex(apps[i].col), apps[i].name, apps[i].glyph, apps[i].cb);
    }
    lv_obj_t * pad = lv_obj_create(page);                   // makes the content exactly `pages` full screens tall (nothing below the last page)
    lv_obj_remove_style_all(pad);
    lv_obj_set_size(pad, 1, 1);
    lv_obj_set_pos(pad, 0, pages * PANEL_H - 1);
    lv_obj_remove_flag(pad, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
}
