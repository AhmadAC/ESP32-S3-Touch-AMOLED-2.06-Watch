// File: Smartwatch_OS/main/app_dog_ui.c
//
// The Dog app screen: one page that scrolls vertically (swipe up / down). Sections, top to bottom:
//   MOTION  STOP + Stand, Sit, Crawl, Leap, Stretch Dn, Stretch Bk, Step Fwd, Step Bwd
//   TRICKS  four waves, Relax
//   SOUND   Bark, Test Beep, Vol - / Vol +
//   SENSOR  ENABLED / DISABLED, live distance, safety halt threshold, tripped / cleared action and audio (tap to change)
//   GYRO    speed slider, GYRO on / off, ZERO
// The BOOT button jumps to the next section (app_dog_ui_next_section). All state lives in app_dog.c; this file only
// builds widgets and shows a dog_view_t snapshot. To add a gesture button, add a line to MOTION[] or TRICKS[].
#include "app_dog_internal.h"
#include "apps_hub.h"
#include "robot_link.h"
#include "esp_timer.h"
#include <stdio.h>
#include <string.h>

#define PAGE_TOP    80            // below the header (Back button, title, link status)
#define PAGE_H      422
#define SCR_W       410
#define X0          15
#define X1          210
#define BW          185
#define BH          56
#define PITCH       64
#define FULL_W      380
#define TOAST_MS    1300

#define C_BTN       0x1E293B      // same slate as the web app buttons
#define C_BORDER    0x334155
#define C_STOP      0x475569
#define C_BARK      0x0F766E
#define C_RELAX     0x7F1D1D
#define C_ON        0x10B981
#define C_OFF       0x475569
#define C_ACCENT    0x38BDF8
#define C_DIM       0x9AA5B8

typedef struct {
    uint8_t     id;
    const char *label;
} gbtn_t;

static const gbtn_t MOTION[] = {
    { DOG_G_STAND,        "Stand"      },
    { DOG_G_SIT,          "Sit"        },
    { DOG_G_CRAWL,        "Crawl"      },
    { DOG_G_LEAP,         "Leap"       },
    { DOG_G_STRETCH_DOWN, "Stretch Dn" },
    { DOG_G_STRETCH_BACK, "Stretch Bk" },
    // The dog's step animations walk the opposite way to their old names, so the labels are swapped to match.
    { DOG_G_STEP_BACK,    "Step Fwd"   },
    { DOG_G_STEP_FWD,     "Step Bwd"   },
};
static const gbtn_t TRICKS[] = {
    { DOG_G_WAVE_L,       "Wave L"      },
    { DOG_G_WAVE_R,       "Wave R"      },
    { DOG_G_WAVE_BL,      "Back Wave L" },
    { DOG_G_WAVE_BR,      "Back Wave R" },
};
static const gbtn_t BTN_RELAX = { DOG_G_RELAX,    "Relax" };
static const gbtn_t BTN_BARK  = { DOG_G_BARK,     "Bark" };
static const gbtn_t BTN_BEEP  = { DOG_G_BEEP,     "Test Beep" };
static const gbtn_t BTN_VOLD  = { DOG_G_VOL_DOWN, "Vol -" };
static const gbtn_t BTN_VOLU  = { DOG_G_VOL_UP,   "Vol +" };
#define N_MOTION ((int)(sizeof(MOTION) / sizeof(MOTION[0])))
#define N_TRICKS ((int)(sizeof(TRICKS) / sizeof(TRICKS[0])))

static const char *TRIP_ACT_TXT[]  = { "Sit", "Stop", "Walk Back", "None" };
static const char *CLEAR_ACT_TXT[] = { "Stand Up", "Walk Fwd", "None" };
static const char *AUDIO_TXT[]     = { "Test Tone", "Dog Bark", "Mute" };

#define MAX_SECTIONS 6
static const char *s_sec_name[MAX_SECTIONS];
static int s_sec_y[MAX_SECTIONS];
static int s_n_sec = 0;

static lv_obj_t *s_page = NULL, *s_title = NULL, *s_toast = NULL;
static uint32_t s_toast_until = 0;
static int s_title_sec = -1;
static uint32_t c_sens_bg, c_dist, c_tag, c_gyro_bg;      // last colours set, so unchanged colours are not redrawn

static lv_obj_t *s_vol_lbl;
static lv_obj_t *s_sens_btn, *s_sens_btn_lbl, *s_dist_lbl, *s_tag_lbl, *s_th_lbl, *s_th_slider;
static lv_obj_t *s_cfg_lbl[4];
static lv_obj_t *s_speed_lbl, *s_read_lbl, *s_gyro_btn, *s_gyro_lbl;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------- small helpers
static void set_txt(lv_obj_t *l, const char *t) {         // only redraw when the text really changed
    if (l && strcmp(lv_label_get_text(l), t) != 0) lv_label_set_text(l, t);
}

static void set_txt_col(lv_obj_t *l, uint32_t col, uint32_t *cache) {
    if (l && *cache != col) { lv_obj_set_style_text_color(l, lv_color_hex(col), 0); *cache = col; }
}

static void set_bg(lv_obj_t *b, uint32_t col, uint32_t *cache) {
    if (b && *cache != col) { lv_obj_set_style_bg_color(b, lv_color_hex(col), 0); *cache = col; }
}

static void toast(const char *text) {
    if (!s_toast) return;
    lv_label_set_text(s_toast, text);
    lv_obj_remove_flag(s_toast, LV_OBJ_FLAG_HIDDEN);
    lv_obj_align(s_toast, LV_ALIGN_BOTTOM_MID, 0, -40);
    s_toast_until = now_ms() + TOAST_MS;
}

static lv_obj_t *mk_btn(lv_obj_t *p, int x, int y, int w, int h, uint32_t col, const char *txt, const lv_font_t *font) {
    lv_obj_t *b = apps_button(p, x, y, w, h, lv_color_hex(col), txt, font);
    lv_obj_set_style_radius(b, 14, 0);
    lv_obj_set_style_border_width(b, 2, 0);
    lv_obj_set_style_border_color(b, lv_color_hex(C_BORDER), 0);
    return b;
}

static lv_obj_t *mk_label(lv_obj_t *p, int x, int y, const lv_font_t *font, uint32_t col, const char *txt) {
    lv_obj_t *l = lv_label_create(p);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(col), 0);
    lv_obj_set_pos(l, x, y);
    return l;
}

// Section header: remembers where the section starts (BOOT jumps there), draws the name, advances *y.
static void section(int *y, const char *name) {
    if (s_n_sec < MAX_SECTIONS) { s_sec_name[s_n_sec] = name; s_sec_y[s_n_sec] = *y; s_n_sec++; }
    mk_label(s_page, 20, *y + 2, &lv_font_montserrat_14, C_ACCENT, name);
    *y += 28;
}

// ---------------------------------------------------------------- callbacks
static void gesture_cb(lv_event_t *e) {
    const gbtn_t *g = (const gbtn_t *)lv_event_get_user_data(e);
    if (!g) return;
    char buf[40];
    if (app_dog_send_gesture(g->id)) snprintf(buf, sizeof(buf), "Sent: %s", g->label);
    else snprintf(buf, sizeof(buf), "Dog not linked");
    toast(buf);
}

static void stop_cb(lv_event_t *e) {
    (void)e;
    app_dog_stop();
    toast("Stopped");
}

static void sensor_toggle_cb(lv_event_t *e) {
    (void)e;
    if (app_dog_send_gesture(DOG_G_SENSOR_TOGGLE)) toast("Sensor toggle sent");
    else toast("Dog not linked");
}

static void th_cb(lv_event_t *e) {
    lv_obj_t *sl = lv_event_get_target(e);
    int v = (int)lv_slider_get_value(sl);
    if (lv_event_get_code(e) == LV_EVENT_RELEASED) { app_dog_sensor_save(); return; }
    app_dog_sensor_set_threshold((uint8_t)v);
    char buf[40];
    snprintf(buf, sizeof(buf), "SAFETY HALT THRESHOLD  %d cm", v);
    set_txt(s_th_lbl, buf);
}

static void cycle_cb(lv_event_t *e) {
    int which = (int)(intptr_t)lv_event_get_user_data(e);
    app_dog_sensor_cycle(which);
    app_dog_ui_refresh();
}

static void speed_cb(lv_event_t *e) {
    lv_obj_t *sl = lv_event_get_target(e);
    app_dog_set_speed((uint8_t)lv_slider_get_value(sl));
    app_dog_ui_refresh();
}

static void gyro_cb(lv_event_t *e)  { (void)e; app_dog_gyro_toggle(); app_dog_ui_refresh(); }
static void zero_cb(lv_event_t *e)  { (void)e; app_dog_gyro_zero(); }
static void axis_cb(lv_event_t *e)  { (void)e; app_dog_gyro_axis_toggle(); app_dog_ui_refresh(); }

// ---------------------------------------------------------------- build
static void style_slider(lv_obj_t *sl) {
    lv_obj_set_style_bg_color(sl, lv_color_hex(0x2A3342), LV_PART_MAIN);
    lv_obj_set_style_bg_color(sl, lv_color_hex(C_ACCENT), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(sl, lv_color_hex(C_ACCENT), LV_PART_KNOB);
    lv_obj_set_style_pad_all(sl, 7, LV_PART_KNOB);
}

static void grid(const gbtn_t *list, int n, int *y) {
    for (int i = 0; i < n; i++) {
        int col = i % 2, row = i / 2;
        lv_obj_t *b = mk_btn(s_page, col ? X1 : X0, *y + row * PITCH, BW, BH, C_BTN, list[i].label, &lv_font_montserrat_20);
        lv_obj_add_event_cb(b, gesture_cb, LV_EVENT_CLICKED, (void *)&list[i]);
    }
    *y += ((n + 1) / 2) * PITCH;
}

void app_dog_ui_create(lv_obj_t *root) {
    s_n_sec = 0;
    s_title_sec = -1;
    s_toast_until = 0;
    c_sens_bg = c_dist = c_tag = c_gyro_bg = 0xFFFFFFFF;      // force the first refresh to set every colour
    dog_view_t v;
    app_dog_get_view(&v);

    s_title = lv_label_create(root);
    lv_label_set_text(s_title, "MOTION");
    lv_label_set_long_mode(s_title, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(s_title, 100);
    lv_obj_set_style_text_font(s_title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_title, lv_color_hex(0xF97316), 0);
    lv_obj_set_pos(s_title, 154, 34);

    s_page = lv_obj_create(root);
    lv_obj_remove_style_all(s_page);
    lv_obj_set_size(s_page, SCR_W, PAGE_H);
    lv_obj_set_pos(s_page, 0, PAGE_TOP);
    lv_obj_set_scroll_dir(s_page, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(s_page, LV_SCROLLBAR_MODE_OFF);
    lv_obj_add_flag(s_page, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    int y = 0;

    // ---- MOTION
    section(&y, "MOTION");
    lv_obj_t *stop = mk_btn(s_page, X0, y, FULL_W, 62, C_STOP, "STOP", &lv_font_montserrat_14);
    lv_obj_align(lv_obj_get_child(stop, 0), LV_ALIGN_CENTER, 0, 15);
    lv_obj_t *sq = lv_obj_create(stop);                         // white square, drawn with a plain object (no icon font)
    lv_obj_remove_style_all(sq);
    lv_obj_set_size(sq, 16, 16);
    lv_obj_set_style_bg_color(sq, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(sq, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(sq, 3, 0);
    lv_obj_remove_flag(sq, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_align(sq, LV_ALIGN_CENTER, 0, -13);
    lv_obj_add_event_cb(stop, stop_cb, LV_EVENT_CLICKED, NULL);
    y += 72;
    grid(MOTION, N_MOTION, &y);
    y += 8;

    // ---- TRICKS
    section(&y, "TRICKS");
    grid(TRICKS, N_TRICKS, &y);
    lv_obj_t *rb = mk_btn(s_page, X0, y, FULL_W, BH, C_RELAX, BTN_RELAX.label, &lv_font_montserrat_20);
    lv_obj_add_event_cb(rb, gesture_cb, LV_EVENT_CLICKED, (void *)&BTN_RELAX);
    y += PITCH + 8;

    // ---- SOUND
    int hdr_y = y;
    section(&y, "SOUND");
    s_vol_lbl = mk_label(s_page, 200, hdr_y + 2, &lv_font_montserrat_14, 0x34D399, "VOL --");
    lv_obj_set_width(s_vol_lbl, 195);
    lv_obj_set_style_text_align(s_vol_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_t *bk = mk_btn(s_page, X0, y, BW, BH, C_BARK, BTN_BARK.label, &lv_font_montserrat_20);
    lv_obj_add_event_cb(bk, gesture_cb, LV_EVENT_CLICKED, (void *)&BTN_BARK);
    lv_obj_t *bp = mk_btn(s_page, X1, y, BW, BH, C_BTN, BTN_BEEP.label, &lv_font_montserrat_20);
    lv_obj_add_event_cb(bp, gesture_cb, LV_EVENT_CLICKED, (void *)&BTN_BEEP);
    y += PITCH;
    lv_obj_t *vd = mk_btn(s_page, X0, y, BW, BH, C_BTN, BTN_VOLD.label, &lv_font_montserrat_20);
    lv_obj_add_event_cb(vd, gesture_cb, LV_EVENT_CLICKED, (void *)&BTN_VOLD);
    lv_obj_t *vu = mk_btn(s_page, X1, y, BW, BH, C_BTN, BTN_VOLU.label, &lv_font_montserrat_20);
    lv_obj_add_event_cb(vu, gesture_cb, LV_EVENT_CLICKED, (void *)&BTN_VOLU);
    y += PITCH + 8;

    // ---- SENSOR
    section(&y, "OBSTACLE SENSOR");
    s_sens_btn = mk_btn(s_page, X0, y, FULL_W, BH, C_OFF, "DISABLED", &lv_font_montserrat_20);
    s_sens_btn_lbl = lv_obj_get_child(s_sens_btn, 0);
    lv_obj_add_event_cb(s_sens_btn, sensor_toggle_cb, LV_EVENT_CLICKED, NULL);
    y += PITCH;

    s_dist_lbl = mk_label(s_page, 22, y, &lv_font_montserrat_32, 0x66707F, "--");
    s_tag_lbl = mk_label(s_page, 195, y + 12, &lv_font_montserrat_14, C_DIM, "STANDBY");
    lv_obj_set_width(s_tag_lbl, 200);
    lv_obj_set_style_text_align(s_tag_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    y += 44;

    char buf[48];
    snprintf(buf, sizeof(buf), "SAFETY HALT THRESHOLD  %d cm", v.th);
    s_th_lbl = mk_label(s_page, 20, y, &lv_font_montserrat_14, C_DIM, buf);
    y += 26;
    s_th_slider = lv_slider_create(s_page);
    lv_obj_set_pos(s_th_slider, 26, y);
    lv_obj_set_size(s_th_slider, 358, 18);
    lv_slider_set_range(s_th_slider, DOG_SENSOR_TH_MIN, DOG_SENSOR_TH_MAX);
    lv_slider_set_value(s_th_slider, v.th, LV_ANIM_OFF);
    style_slider(s_th_slider);
    lv_obj_add_event_cb(s_th_slider, th_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(s_th_slider, th_cb, LV_EVENT_RELEASED, NULL);
    y += 40;

    // four settings: tap a button to step to the next choice
    static const char *CAPTION[4] = { "TRIPPED ACTION", "CLEARED ACTION", "TRIPPED AUDIO", "CLEARED AUDIO" };
    static const int   WHICH[4]   = { DOG_SENS_TRIP_ACT, DOG_SENS_CLEAR_ACT, DOG_SENS_TRIP_AUD, DOG_SENS_CLEAR_AUD };
    for (int i = 0; i < 4; i++) {
        int col = i % 2, row = i / 2;
        int cx = col ? X1 : X0, cy = y + row * 82;
        mk_label(s_page, cx + 4, cy, &lv_font_montserrat_14, C_DIM, CAPTION[i]);
        lv_obj_t *b = mk_btn(s_page, cx, cy + 20, BW, 52, C_BTN, "", &lv_font_montserrat_20);
        s_cfg_lbl[i] = lv_obj_get_child(b, 0);
        lv_obj_add_event_cb(b, cycle_cb, LV_EVENT_CLICKED, (void *)(intptr_t)WHICH[i]);
    }
    y += 2 * 82;
    mk_label(s_page, 20, y, &lv_font_montserrat_14, 0x66707F, "Tap a setting to change it");
    y += 38;

    // ---- GYRO
    section(&y, "SPEED AND GYRO");
    snprintf(buf, sizeof(buf), "SPEED  %d%%", v.speed);
    s_speed_lbl = mk_label(s_page, 20, y, &lv_font_montserrat_14, C_DIM, buf);
    s_read_lbl = mk_label(s_page, 150, y, &lv_font_montserrat_14, 0x7DD3FC, "Steer by Roll (tap)");
    lv_obj_set_width(s_read_lbl, 240);
    lv_obj_set_style_text_align(s_read_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_add_flag(s_read_lbl, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(s_read_lbl, 14);
    lv_obj_add_event_cb(s_read_lbl, axis_cb, LV_EVENT_CLICKED, NULL);
    y += 30;
    lv_obj_t *sp = lv_slider_create(s_page);
    lv_obj_set_pos(sp, 26, y);
    lv_obj_set_size(sp, 358, 18);
    lv_slider_set_range(sp, 20, 100);
    lv_slider_set_value(sp, v.speed, LV_ANIM_OFF);
    style_slider(sp);
    lv_obj_add_event_cb(sp, speed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    y += 36;
    s_gyro_btn = mk_btn(s_page, X0, y, BW, BH, C_BTN, "GYRO: OFF", &lv_font_montserrat_20);
    s_gyro_lbl = lv_obj_get_child(s_gyro_btn, 0);
    lv_obj_add_event_cb(s_gyro_btn, gyro_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *zb = mk_btn(s_page, X1, y, BW, BH, C_BTN, "ZERO", &lv_font_montserrat_20);
    lv_obj_add_event_cb(zb, zero_cb, LV_EVENT_CLICKED, NULL);
    y += PITCH;

    lv_obj_t *pad = lv_obj_create(s_page);                      // empty spacer: room to scroll the last row clear of the screen edge
    lv_obj_remove_style_all(pad);
    lv_obj_set_size(pad, 1, 1);
    lv_obj_set_pos(pad, 0, y + 50);
    lv_obj_remove_flag(pad, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    // toast: sits on the root above the page so it does not scroll
    s_toast = lv_label_create(root);
    lv_label_set_text(s_toast, "");
    lv_obj_set_style_text_font(s_toast, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_toast, lv_color_white(), 0);
    lv_obj_set_style_bg_color(s_toast, lv_color_hex(0x334155), 0);
    lv_obj_set_style_bg_opa(s_toast, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_toast, 14, 0);
    lv_obj_set_style_pad_hor(s_toast, 14, 0);
    lv_obj_set_style_pad_ver(s_toast, 8, 0);
    lv_obj_add_flag(s_toast, LV_OBJ_FLAG_HIDDEN);
}

void app_dog_ui_close(void) {
    s_page = s_title = s_toast = NULL;
    s_vol_lbl = s_sens_btn = s_sens_btn_lbl = s_dist_lbl = s_tag_lbl = s_th_lbl = s_th_slider = NULL;
    for (int i = 0; i < 4; i++) s_cfg_lbl[i] = NULL;
    s_speed_lbl = s_read_lbl = s_gyro_btn = s_gyro_lbl = NULL;
    s_n_sec = 0;
}

// ---------------------------------------------------------------- scrolling / title
static int current_section(void) {
    if (!s_page || s_n_sec == 0) return 0;
    int sy = (int)lv_obj_get_scroll_y(s_page);
    int cur = 0;
    for (int i = 0; i < s_n_sec; i++) if (s_sec_y[i] <= sy + 60) cur = i;
    if (lv_obj_get_scroll_bottom(s_page) <= 4) cur = s_n_sec - 1;
    return cur;
}

void app_dog_ui_next_section(void) {
    if (!s_page || s_n_sec == 0) return;
    int sy = (int)lv_obj_get_scroll_y(s_page);
    int max_y = sy + (int)lv_obj_get_scroll_bottom(s_page);
    int target = 0;                                             // none further down: wrap to the top
    for (int i = 0; i < s_n_sec; i++) {
        if (s_sec_y[i] > sy + 20 && s_sec_y[i] <= max_y) { target = s_sec_y[i]; break; }
    }
    lv_obj_scroll_to_y(s_page, target, LV_ANIM_OFF);
}

void app_dog_ui_tick(void) {
    if (s_toast && s_toast_until != 0 && (int32_t)(now_ms() - s_toast_until) >= 0) {
        lv_obj_add_flag(s_toast, LV_OBJ_FLAG_HIDDEN);
        s_toast_until = 0;
    }
    if (s_page && s_title && s_n_sec > 0) {
        int cur = current_section();
        if (cur != s_title_sec) {
            s_title_sec = cur;
            static const char *TITLE[MAX_SECTIONS] = { "MOTION", "TRICKS", "SOUND", "SENSOR", "GYRO", "" };
            lv_label_set_text(s_title, TITLE[cur]);
        }
    }
}

// ---------------------------------------------------------------- live values
void app_dog_ui_refresh(void) {
    if (!s_page) return;
    dog_view_t v;
    app_dog_get_view(&v);
    char buf[64];

    // header (right side): link state, distance
    lv_obj_t *st = apps_status_label();
    if (st) {
        if (!v.link_ok) snprintf(buf, sizeof(buf), "RADIO ERROR");
        else if (!v.linked) snprintf(buf, sizeof(buf), "SEARCH CH %d", (int)v.chan);
        else if (v.flags & DOG_FLAG_SAFETY_LOCK) snprintf(buf, sizeof(buf), "LINKED CH %d\nOBSTACLE LOCK", (int)v.chan);
        else if (v.dist != 255) snprintf(buf, sizeof(buf), "LINKED CH %d\nDIST %d cm", (int)v.chan, (int)v.dist);
        else snprintf(buf, sizeof(buf), "LINKED CH %d", (int)v.chan);
        set_txt(st, buf);
    }

    // sound
    if (v.linked && v.vol <= 100) snprintf(buf, sizeof(buf), "VOL %d%%", (int)v.vol);
    else snprintf(buf, sizeof(buf), "VOL --");
    set_txt(s_vol_lbl, buf);

    // sensor
    bool armed = v.linked && (v.flags & DOG_FLAG_SENSOR_ARMED);
    set_txt(s_sens_btn_lbl, armed ? "ENABLED" : "DISABLED");
    set_bg(s_sens_btn, armed ? C_ON : C_OFF, &c_sens_bg);

    uint32_t dcol = 0x66707F;
    if (v.linked && v.dist != 255 && v.dist > 0) {
        snprintf(buf, sizeof(buf), "%d cm", (int)v.dist);
        dcol = !armed ? C_ACCENT : (v.dist < v.th ? 0xEF4444 : C_ON);
    } else if (v.linked) {
        snprintf(buf, sizeof(buf), "No Echo");
        dcol = 0xF59E0B;
    } else {
        snprintf(buf, sizeof(buf), "--");
    }
    set_txt(s_dist_lbl, buf);
    set_txt_col(s_dist_lbl, dcol, &c_dist);

    const char *tag = !v.linked ? "NO LINK" : (!armed ? "MONITOR ONLY" : (v.tripped ? "TRIPPED" : "ARMED"));
    set_txt(s_tag_lbl, tag);
    set_txt_col(s_tag_lbl, !v.linked ? C_DIM : (!armed ? C_ACCENT : (v.tripped ? 0xEF4444 : C_ON)), &c_tag);

    snprintf(buf, sizeof(buf), "SAFETY HALT THRESHOLD  %d cm", (int)v.th);
    set_txt(s_th_lbl, buf);
    set_txt(s_cfg_lbl[0], v.trip_act  < DOG_TA_COUNT ? TRIP_ACT_TXT[v.trip_act]   : "?");
    set_txt(s_cfg_lbl[1], v.clear_act < DOG_CA_COUNT ? CLEAR_ACT_TXT[v.clear_act] : "?");
    set_txt(s_cfg_lbl[2], v.trip_aud  < DOG_AU_COUNT ? AUDIO_TXT[v.trip_aud]      : "?");
    set_txt(s_cfg_lbl[3], v.clear_aud < DOG_AU_COUNT ? AUDIO_TXT[v.clear_aud]     : "?");

    // speed / gyro
    snprintf(buf, sizeof(buf), "SPEED  %d%%", (int)v.speed);
    set_txt(s_speed_lbl, buf);
    set_txt(s_gyro_lbl, v.gyro_on ? "GYRO: ON" : "GYRO: OFF");
    set_bg(s_gyro_btn, v.gyro_on ? 0x2E7D32 : C_BTN, &c_gyro_bg);

    const char *axis = v.steer_yaw ? "Yaw" : "Roll";
    if (!v.link_ok) snprintf(buf, sizeof(buf), "RADIO ERROR");
    else switch (v.gyro_state) {
        case DOG_GYRO_CALIB:   snprintf(buf, sizeof(buf), "Hold still... calibrating"); break;
        case DOG_GYRO_RUN:     snprintf(buf, sizeof(buf), "Pitch %+d  %s %+d", (int)v.g_pitch, axis, (int)v.g_steer); break;
        case DOG_GYRO_MISSING: snprintf(buf, sizeof(buf), "IMU (QMI8658) not found"); break;
        default:               snprintf(buf, sizeof(buf), "Steer by %s (tap)", axis); break;
    }
    set_txt(s_read_lbl, buf);
}
