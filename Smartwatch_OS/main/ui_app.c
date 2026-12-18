
// File: Smartwatch_OS/main/ui_app.c
#include "ui_app.h"
#include "wifi_app.h"
#include "battery.h"
#include "rtc_clock.h"
#include "hardware_button.h"
#include "camera_recv.h"
#include "file_explorer.h"
#include "launcher_icons.h"
#include "apps_hub.h"
#include "phone_link.h"
#include "low_power.h"
#include "volume.h"
#include "display_brightness.h"
#include "beeper.h"
#include "display_guard.h"
#include "verbose_log.h"
#include "sd_card.h"
#include "usb_console.h"
#include "img_core.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "lvgl.h"
#include "cJSON.h"
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <sys/stat.h>
#include <stdint.h>
#include <time.h>
#include <sys/time.h>

#define LCD_H_RES 410
#define LCD_V_RES 502
#define WATCHFACE_JPG_PATH SD_MOUNT_POINT "/WFACE.JPG"
#define WATCHFACE_PNG_PATH SD_MOUNT_POINT "/WFACE.PNG"

extern const lv_font_t arial_160;

#ifdef __cplusplus
extern "C" {
#endif
void esp_restart(void);
i2c_master_bus_handle_t bsp_i2c_get_handle(void);
esp_err_t bsp_i2c_init(void);
#ifdef __cplusplus
}
#endif

static lv_obj_t * tv;
static lv_obj_t * tile_launcher;
static lv_obj_t * tile_clock;
static lv_obj_t * tile_settings;
static lv_obj_t * tile_camera;
lv_obj_t * tile_tools;

static lv_obj_t * clock_bg_img = NULL;
static uint16_t * s_wf_buf = NULL;
static lv_image_dsc_t s_wf_dsc;

static lv_obj_t * label_clock_hours;
static lv_obj_t * label_clock_minutes;
static lv_obj_t * batt_cont;       // top-right battery widget container
static lv_obj_t * lbl_battery;     // "100%" text (top-right, on lv_layer_top)
static lv_obj_t * batt_body;       // battery outline
static lv_obj_t * batt_fill;       // battery level bar
static lv_obj_t * batt_tip;        // battery "nub"
static lv_obj_t * lbl_wifi;
static lv_obj_t * btn_wifi_toggle;
static lv_obj_t * lbl_wifi_toggle;
static lv_obj_t * btn_bt_toggle;
static lv_obj_t * lbl_bt_toggle;
static lv_obj_t * btn_psave;
static lv_obj_t * lbl_psave;
static lv_obj_t * btn_beepscr = NULL;      // Settings: "Beeping screen" on/off
static lv_obj_t * lbl_beepscr = NULL;
static lv_obj_t * reboot_overlay = NULL;
static lv_obj_t * ap_overlay = NULL;       // "Network Setup" full-screen overlay
static bool       ap_started = false;
static lv_obj_t * slider_volume = NULL;    // Settings: volume slider
static lv_obj_t * lbl_volume = NULL;
static lv_obj_t * lbl_timeout = NULL;      // Settings: screen-off timeout button label
lv_obj_t * canvas = NULL;
static lv_obj_t * lbl_cam_status = NULL;
static lv_obj_t * rec_dot = NULL;          // flashing red dot when recording MJPEG

static volatile bool s_cam_ui_active = false;
static bool s_tools_open = false;

// Camera screen touch tracking (vertical flip swipe + double-tap photo)
static lv_point_t s_cam_press;
static lv_point_t s_cam_tap_pt;
static uint32_t   s_cam_press_ms = 0;
static uint32_t   s_cam_tap_ms = 0;
static bool       s_cam_tap_valid = false;

bool ui_is_camera_active(void) { return s_cam_ui_active; }

// ---------------------------------------------------------------------------
// Watch face background loader (safe to call from any task)
// ---------------------------------------------------------------------------
void ui_reload_watchface(void) {
    if (!clock_bg_img) return;
    const char *path = NULL;
    if (sd_card_is_mounted() || sd_card_mount()) {
        struct stat st;
        if (stat(WATCHFACE_JPG_PATH, &st) == 0 && !S_ISDIR(st.st_mode)) path = WATCHFACE_JPG_PATH;
        else if (stat(WATCHFACE_PNG_PATH, &st) == 0 && !S_ISDIR(st.st_mode)) path = WATCHFACE_PNG_PATH;
    }

    if (!path) {
        if (bsp_display_lock(1000)) {
            if (clock_bg_img) {
                lv_obj_add_flag(clock_bg_img, LV_OBJ_FLAG_HIDDEN);
                lv_image_set_src(clock_bg_img, NULL);
            }
            if (s_wf_buf) { heap_caps_free(s_wf_buf); s_wf_buf = NULL; }
            if (tile_clock) lv_obj_invalidate(tile_clock);
            bsp_display_unlock();
        }
        return;
    }

    img_opts_t opts;
    memset(&opts, 0, sizeof(opts));
    opts.max_bytes = img_default_budget();
    img_t im;
    memset(&im, 0, sizeof(im));
    if (img_load(path, &opts, &im) != IMG_OK) {
        ESP_LOGW("UI", "Watchface load failed (%s): %s", path, opts.msg);
        return;
    }

    size_t bytes = (size_t)LCD_H_RES * LCD_V_RES * 2;
    uint16_t *new_buf = (uint16_t *)heap_caps_aligned_alloc(64, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!new_buf) new_buf = (uint16_t *)img_alloc(bytes);
    if (!new_buf) {
        img_release(&im);
        return;
    }
    if (im.w == LCD_H_RES && im.h == LCD_V_RES) {
        memcpy(new_buf, im.pix, bytes);
    } else {
        img_view_t v;
        img_view_fit(&im, &v);
        img_render(&im, &v, new_buf, LCD_H_RES, LCD_V_RES, LCD_H_RES, IMG_Q_SMOOTH);
    }
    img_release(&im);

    if (bsp_display_lock(1000)) {
        uint16_t *old = s_wf_buf;
        s_wf_buf = new_buf;
        memset(&s_wf_dsc, 0, sizeof(s_wf_dsc));
        s_wf_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
        s_wf_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
        s_wf_dsc.header.w = LCD_H_RES;
        s_wf_dsc.header.h = LCD_V_RES;
        s_wf_dsc.header.stride = LCD_H_RES * 2;
        s_wf_dsc.data_size = (uint32_t)bytes;
        s_wf_dsc.data = (const uint8_t *)s_wf_buf;
        if (clock_bg_img) {
            lv_image_set_src(clock_bg_img, &s_wf_dsc);
            lv_obj_remove_flag(clock_bg_img, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_background(clock_bg_img);
        }
        if (tile_clock) lv_obj_invalidate(tile_clock);
        bsp_display_unlock();
        if (old) heap_caps_free(old);
        ESP_LOGI("UI", "Watchface loaded: %s", path);
    } else {
        heap_caps_free(new_buf);
    }
}

// ---------------------------------------------------------------------------
// Clock style: font / colour / size / position of the hour and minute digits.
// Written by the phone app (EspWatch Link -> Clock style) to /sdcard/CLOCK.JSN:
//   {"v":1,"font":"builtin"|"FONTS/NAME.TTF","size":160,"hc":"0096FF","mc":"FFFFFF","sw":2,"sc":"000000","hx":0,"hy":-110,"mx":0,"my":110}
// sw = outline (stroke) width of the digits in px, 0 = none; sc = outline colour. Missing sw = no outline.
// hx/hy/mx/my are offsets of each label's centre from the screen centre (same as lv_obj_align CENTER).
// The compiled-in arial_160 only exists at 160 px ("builtin"). Any other font/size is rendered at run time by
// LVGL TinyTTF from a plain TrueType file that is read into PSRAM. Needs CONFIG_LV_USE_TINY_TTF=y.
// ---------------------------------------------------------------------------
#define CLOCK_CFG_PATH   SD_MOUNT_POINT "/CLOCK.JSN"
#define CLOCK_FONT_MAX   (3u * 1024u * 1024u)
#define CLOCK_SIZE_MIN   40
#define CLOCK_SIZE_MAX   320
#define CLOCK_SW_MAX     12

typedef struct {
    char     font[48];      // "" = built-in, otherwise a path relative to the SD root, e.g. "FONTS/ARIALNB.TTF"
    int      size;
    uint32_t hc, mc;        // 0xRRGGBB
    int      sw;            // outline width in px (0 = none)
    uint32_t sc;            // outline colour 0xRRGGBB
    int      hx, hy, mx, my;
} clock_style_t;

static lv_font_t * s_clock_font = NULL;       // TinyTTF font the clock labels use right now (NULL = built-in)
static uint8_t   * s_clock_font_data = NULL;  // its TTF bytes (TinyTTF keeps a pointer, it does not copy)

static void clock_msg(char *msg, size_t n, const char *text) {
    if (msg && n) snprintf(msg, n, "%s", text);
}

static int clock_json_int(const cJSON *j, const char *key, int def, int lo, int hi) {
    const cJSON *v = cJSON_GetObjectItem(j, key);
    if (!cJSON_IsNumber(v)) return def;
    double x = v->valuedouble;
    if (x < lo) x = lo;
    if (x > hi) x = hi;
    return (int)x;
}

static uint32_t clock_json_color(const cJSON *j, const char *key, uint32_t def) {
    const cJSON *v = cJSON_GetObjectItem(j, key);
    if (!cJSON_IsString(v) || strlen(v->valuestring) != 6) return def;
    char *end = NULL;
    unsigned long c = strtoul(v->valuestring, &end, 16);
    return (end && *end == '\0') ? (uint32_t)c : def;
}

// No file = defaults (the original look). A file that exists but is broken = error, nothing is changed.
static bool clock_style_load(clock_style_t *s, char *msg, size_t msg_len) {
    memset(s, 0, sizeof(*s));
    s->size = 160; s->hc = 0x0096FF; s->mc = 0xFFFFFF; s->hy = -110; s->my = 110;
    s->sw = 0; s->sc = 0x000000;

    struct stat st;
    if (stat(CLOCK_CFG_PATH, &st) != 0 || S_ISDIR(st.st_mode)) return true;
    if (st.st_size <= 0 || st.st_size > 2048) { clock_msg(msg, msg_len, "CLOCK.JSN has a bad size"); return false; }

    char *txt = (char *)malloc((size_t)st.st_size + 1);
    if (!txt) { clock_msg(msg, msg_len, "Out of memory"); return false; }
    FILE *f = fopen(CLOCK_CFG_PATH, "rb");
    size_t n = f ? fread(txt, 1, (size_t)st.st_size, f) : 0;
    if (f) fclose(f);
    txt[n] = '\0';
    cJSON *j = cJSON_ParseWithLength(txt, n);
    free(txt);
    if (!j) { clock_msg(msg, msg_len, "CLOCK.JSN is not valid JSON"); return false; }

    const cJSON *fo = cJSON_GetObjectItem(j, "font");
    if (cJSON_IsString(fo) && strcmp(fo->valuestring, "builtin") != 0) {
        const char *p = fo->valuestring;
        if (!p[0] || strlen(p) >= sizeof(s->font) || p[0] == '/' || strstr(p, "..")) {
            cJSON_Delete(j);
            clock_msg(msg, msg_len, "Bad font path in CLOCK.JSN");
            return false;
        }
        snprintf(s->font, sizeof(s->font), "%s", p);
    }
    s->size = clock_json_int(j, "size", 160, CLOCK_SIZE_MIN, CLOCK_SIZE_MAX);
    s->hc = clock_json_color(j, "hc", s->hc);
    s->mc = clock_json_color(j, "mc", s->mc);
    s->sw = clock_json_int(j, "sw", 0, 0, CLOCK_SW_MAX);
    s->sc = clock_json_color(j, "sc", s->sc);
    s->hx = clock_json_int(j, "hx", 0, -LCD_H_RES, LCD_H_RES);
    s->hy = clock_json_int(j, "hy", -110, -LCD_V_RES, LCD_V_RES);
    s->mx = clock_json_int(j, "mx", 0, -LCD_H_RES, LCD_H_RES);
    s->my = clock_json_int(j, "my", 110, -LCD_V_RES, LCD_V_RES);
    cJSON_Delete(j);
    return true;
}

// Reads the TTF into PSRAM. Slow (SD), so it runs before the LVGL lock is taken.
static uint8_t *clock_font_read(const char *rel, size_t *len, char *msg, size_t msg_len) {
    char path[96];
    snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, rel);
    struct stat st;
    if (stat(path, &st) != 0 || S_ISDIR(st.st_mode)) { clock_msg(msg, msg_len, "Font file not found on the SD card"); return NULL; }
    if (st.st_size < 64 || (size_t)st.st_size > CLOCK_FONT_MAX) { clock_msg(msg, msg_len, "Font file size not supported (max 3 MB)"); return NULL; }
    uint8_t *buf = (uint8_t *)heap_caps_malloc((size_t)st.st_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) { clock_msg(msg, msg_len, "Not enough memory for the font"); return NULL; }
    FILE *f = fopen(path, "rb");
    size_t got = f ? fread(buf, 1, (size_t)st.st_size, f) : 0;
    if (f) fclose(f);
    if (got != (size_t)st.st_size) { heap_caps_free(buf); clock_msg(msg, msg_len, "Could not read the font file"); return NULL; }
    *len = got;
    return buf;
}

// ---------------------------------------------------------------------------
// Digit outline (stroke).
// LVGL has no text-outline style, so each digit label gets a second object behind it: a bitmap of the label's
// own rendering (lv_snapshot_take) whose alpha is grown by `sw` px (exact circular dilation, anti-aliased edge)
// and filled with the outline colour. The label is drawn on top, so the outline shows around the digits only.
// The bitmap is rebuilt only when the text or the style changes (once a minute), so swiping tiles stays cheap.
// Needs CONFIG_LV_USE_SNAPSHOT=y. The label gets `sw` px padding so the outline has room outside the glyphs;
// the padding is symmetric, so the digits do not move.
// ---------------------------------------------------------------------------
#if LV_USE_SNAPSHOT
// lv_snapshot_take() returns an lv_draw_buf_t *, but lv_snapshot_free() is declared with lv_image_dsc_t * in some LVGL 9.x versions
// (both are the same object underneath), so the cast keeps this building on every version.
#define OUTLINE_SNAP_FREE(s)  lv_snapshot_free((lv_image_dsc_t *)(s))

typedef struct {
    lv_obj_t      *label;     // digits this outline belongs to
    lv_obj_t      *img;       // outline bitmap, kept directly below the label
    uint32_t      *pix;       // ARGB8888 pixels (PSRAM)
    lv_image_dsc_t dsc;
    char           text[8];   // text / style the bitmap was built for
    int            sw;
    uint32_t       sc;
} clock_outline_t;

static clock_outline_t s_ol[2];          // 0 = hours, 1 = minutes
static int      s_ol_sw = 0;             // requested outline (0 = off)
static uint32_t s_ol_sc = 0;

static void outline_drop(clock_outline_t *o) {
    if (o->img) { lv_obj_delete(o->img); o->img = NULL; }
    if (o->pix) { heap_caps_free(o->pix); o->pix = NULL; }
    o->text[0] = '\0';
    o->sw = 0;
}

// Renders the label to a bitmap and builds the outline bitmap from its alpha channel. LVGL lock held.
static bool outline_build(clock_outline_t *o, int sw, uint32_t sc) {
    lv_obj_update_layout(o->label);
    lv_draw_buf_t *snap = lv_snapshot_take(o->label, LV_COLOR_FORMAT_ARGB8888);
    if (!snap) return false;

    const int w = (int)snap->header.w, h = (int)snap->header.h;
    const size_t stride = snap->header.stride;
    const uint8_t *src = (const uint8_t *)snap->data;
    const int R = sw + 1;                                  // distances >= R are "far" (outline alpha is 0 there)
    const size_t n = (size_t)w * (size_t)h;
    if (w <= 0 || h <= 0 || !src) { OUTLINE_SNAP_FREE(snap); return false; }

    uint8_t  *vd  = (uint8_t *)heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t  *dc  = (uint8_t *)heap_caps_malloc((size_t)w, MALLOC_CAP_8BIT);
    uint32_t *out = (uint32_t *)heap_caps_aligned_alloc(64, n * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!vd || !dc || !out) {
        if (vd) heap_caps_free(vd);
        if (dc) heap_caps_free(dc);
        if (out) heap_caps_free(out);
        OUTLINE_SNAP_FREE(snap);
        return false;
    }

    // Pass 1: vertical distance (capped at R) from every pixel to the nearest glyph pixel (alpha >= 128) in its column.
    // Done row by row (top-down, then bottom-up) so the PSRAM is read sequentially.
    memset(dc, R, (size_t)w);
    for (int y = 0; y < h; y++) {
        const uint8_t *srow = src + (size_t)y * stride;
        uint8_t *vrow = vd + (size_t)y * w;
        for (int x = 0; x < w; x++) {
            if (srow[x * 4 + 3] >= 128) dc[x] = 0; else if (dc[x] < R) dc[x]++;
            vrow[x] = dc[x];
        }
    }
    memset(dc, R, (size_t)w);
    for (int y = h - 1; y >= 0; y--) {
        const uint8_t *srow = src + (size_t)y * stride;
        uint8_t *vrow = vd + (size_t)y * w;
        for (int x = 0; x < w; x++) {
            if (srow[x * 4 + 3] >= 128) dc[x] = 0; else if (dc[x] < R) dc[x]++;
            if (dc[x] < vrow[x]) vrow[x] = dc[x];
        }
    }

    // Pass 2: exact euclidean distance = min over dx of dx^2 + vertical^2, then distance -> alpha (1 px soft edge).
    uint8_t alut[(CLOCK_SW_MAX + 1) * (CLOCK_SW_MAX + 1) + 1];
    const int maxd2 = R * R;
    for (int i = 0; i <= maxd2; i++) {
        float a = (float)sw + 0.5f - sqrtf((float)i);
        alut[i] = (a <= 0.0f) ? 0 : (a >= 1.0f) ? 255 : (uint8_t)(a * 255.0f + 0.5f);
    }
    const uint32_t rgb = sc & 0xFFFFFFu;
    for (int y = 0; y < h; y++) {
        const uint8_t *vrow = vd + (size_t)y * w;
        uint32_t *orow = out + (size_t)y * w;
        for (int x = 0; x < w; x++) {
            int best = maxd2 + 1;
            const int x0 = (x - R < 0) ? -x : -R;
            const int x1 = (x + R >= w) ? (w - 1 - x) : R;
            for (int dx = x0; dx <= x1; dx++) {
                const int v = vrow[x + dx];
                const int d2 = dx * dx + v * v;
                if (d2 < best) best = d2;
            }
            const uint8_t a = (best <= maxd2) ? alut[best] : 0;
            orow[x] = a ? (((uint32_t)a << 24) | rgb) : 0u;
        }
    }
    heap_caps_free(vd);
    heap_caps_free(dc);
    OUTLINE_SNAP_FREE(snap);

    // Swap the new bitmap in. The source is cleared first so the image never points at freed memory.
    lv_image_set_src(o->img, NULL);
    if (o->pix) heap_caps_free(o->pix);
    o->pix = out;
    memset(&o->dsc, 0, sizeof(o->dsc));
    o->dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    o->dsc.header.cf = LV_COLOR_FORMAT_ARGB8888;
    o->dsc.header.w = (uint32_t)w;
    o->dsc.header.h = (uint32_t)h;
    o->dsc.header.stride = (uint32_t)w * 4u;
    o->dsc.data_size = (uint32_t)(n * 4u);
    o->dsc.data = (const uint8_t *)o->pix;
    lv_image_set_src(o->img, &o->dsc);
    lv_obj_set_size(o->img, w, h);
    lv_obj_align_to(o->img, o->label, LV_ALIGN_CENTER, 0, 0);
    return true;
}

// Brings both outlines in line with s_ol_sw / s_ol_sc and the current digits. LVGL lock held.
// force = rebuild even if text and style look unchanged (font, size or position changed).
static bool clock_outline_refresh(bool force) {
    bool ok = true;
    lv_obj_t *lbl[2] = { label_clock_hours, label_clock_minutes };
    for (int i = 0; i < 2; i++) {
        clock_outline_t *o = &s_ol[i];
        o->label = lbl[i];
        if (!o->label) continue;
        if (s_ol_sw <= 0) { outline_drop(o); continue; }

        const char *t = lv_label_get_text(o->label);
        if (!t) t = "";
        if (!force && o->pix && o->sw == s_ol_sw && o->sc == s_ol_sc && strcmp(o->text, t) == 0) continue;

        if (!o->img) {
            o->img = lv_image_create(lv_obj_get_parent(o->label));
            lv_obj_remove_flag(o->img, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_move_to_index(o->img, lv_obj_get_index(o->label));      // directly below its digits
        }
        if (outline_build(o, s_ol_sw, s_ol_sc)) {
            o->sw = s_ol_sw; o->sc = s_ol_sc;
            snprintf(o->text, sizeof(o->text), "%s", t);
        } else {
            ESP_LOGW("UI", "Clock outline not built (out of memory?)");
            outline_drop(o);
            ok = false;
        }
    }
    return ok;
}
#else
static bool clock_outline_refresh(bool force) { (void)force; return true; }
#endif

bool ui_reload_clock_style(char *msg, size_t msg_len) {
    clock_msg(msg, msg_len, "");
    if (!label_clock_hours || !label_clock_minutes) { clock_msg(msg, msg_len, "Clock screen not ready"); return false; }
    if (!(sd_card_is_mounted() || sd_card_mount())) { clock_msg(msg, msg_len, "SD card not mounted"); return false; }

    clock_style_t cs;
    if (!clock_style_load(&cs, msg, msg_len)) return false;

    bool ok = true;
    uint8_t *buf = NULL;
    size_t buf_len = 0;
    if (cs.font[0]) {
#if LV_USE_TINY_TTF
        buf = clock_font_read(cs.font, &buf_len, msg, msg_len);
        if (!buf) ok = false;                       // fall back to the built-in font, still apply colour/position
#else
        clock_msg(msg, msg_len, "Firmware built without CONFIG_LV_USE_TINY_TTF");
        ok = false;
#endif
    }

    if (!bsp_display_lock(2000)) {
        if (buf) heap_caps_free(buf);
        clock_msg(msg, msg_len, "Display busy, try again");
        return false;
    }

    lv_font_t *nf = NULL;
#if LV_USE_TINY_TTF
    if (buf) {
        nf = lv_tiny_ttf_create_data(buf, buf_len, cs.size);
        if (!nf) { clock_msg(msg, msg_len, "Font rejected: use a plain TrueType (.ttf) file"); ok = false; }
    }
#endif
    const lv_font_t *use = nf ? nf : &arial_160;
    lv_obj_set_style_text_font(label_clock_hours, use, 0);
    lv_obj_set_style_text_font(label_clock_minutes, use, 0);
    lv_obj_set_style_text_color(label_clock_hours, lv_color_hex(cs.hc), 0);
    lv_obj_set_style_text_color(label_clock_minutes, lv_color_hex(cs.mc), 0);
#if LV_USE_SNAPSHOT
    // Padding = outline width gives the outline room outside the glyphs; it is symmetric, so the digits stay put.
    lv_obj_set_style_pad_all(label_clock_hours, cs.sw, 0);
    lv_obj_set_style_pad_all(label_clock_minutes, cs.sw, 0);
#endif
    lv_obj_align(label_clock_hours, LV_ALIGN_CENTER, cs.hx, cs.hy);
    lv_obj_align(label_clock_minutes, LV_ALIGN_CENTER, cs.mx, cs.my);
#if LV_USE_SNAPSHOT
    s_ol_sw = cs.sw;
    s_ol_sc = cs.sc;
    if (!clock_outline_refresh(true)) { clock_msg(msg, msg_len, "Not enough memory for the outline"); ok = false; }
#else
    if (cs.sw > 0) { clock_msg(msg, msg_len, "Firmware built without CONFIG_LV_USE_SNAPSHOT (no outline)"); ok = false; }
#endif

    // The labels no longer reference the previous font, and the LVGL lock keeps the renderer away from it.
    lv_font_t *old = s_clock_font;
    uint8_t *old_data = s_clock_font_data;
    s_clock_font = nf;
    s_clock_font_data = nf ? buf : NULL;
#if LV_USE_TINY_TTF
    if (old) lv_tiny_ttf_destroy(old);
#endif
    if (tile_clock) lv_obj_invalidate(tile_clock);
    bsp_display_unlock();

    if (old_data) heap_caps_free(old_data);
    if (buf && !nf) heap_caps_free(buf);
    ESP_LOGI("UI", "Clock style applied: font=%s size=%d outline=%d%s", cs.font[0] ? cs.font : "builtin", cs.size, cs.sw, ok ? "" : " (with errors)");
    return ok;
}

static void watchface_boot_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(300));
    ui_reload_watchface();
    char m[96];
    if (!ui_reload_clock_style(m, sizeof(m))) ESP_LOGW("UI", "Clock style not applied: %s", m);
    vTaskDelete(NULL);
}

// ---------------------------------------------------------------------------
// Display-safety helpers
// ---------------------------------------------------------------------------
static lv_timer_t * cam_start_timer = NULL;

static void repaint_timer_cb(lv_timer_t * t) {
    (void)t;
    lv_obj_invalidate(lv_screen_active());
}

static void schedule_full_repaint(uint32_t delay_ms) {
    lv_timer_t * t = lv_timer_create(repaint_timer_cb, delay_ms, NULL);
    lv_timer_set_repeat_count(t, 1);
}

static void cam_start_timer_cb(lv_timer_t * t) {
    (void)t;
    cam_start_timer = NULL;
    start_camera_stream();
    schedule_full_repaint(1500);
}

static void cancel_pending_camera_start(void) {
    if (cam_start_timer) {
        lv_timer_delete(cam_start_timer);
        cam_start_timer = NULL;
    }
}

static void set_battery_visible(bool vis) {
    if (!batt_cont) return;
    if (vis) lv_obj_remove_flag(batt_cont, LV_OBJ_FLAG_HIDDEN);
    else     lv_obj_add_flag(batt_cont, LV_OBJ_FLAG_HIDDEN);
}

static void enter_camera_screen(void) {
    set_battery_visible(false);
    if (s_cam_ui_active) return;
    s_cam_ui_active = true;
    s_cam_tap_valid = false;

    if (canvas) {
        lv_obj_add_flag(canvas, LV_OBJ_FLAG_HIDDEN);
    }
    if (lbl_cam_status) {
        lv_label_set_text(lbl_cam_status, "Searching for Cam...");
        lv_obj_remove_flag(lbl_cam_status, LV_OBJ_FLAG_HIDDEN);
    }

    cancel_pending_camera_start();
    cam_start_timer = lv_timer_create(cam_start_timer_cb, 350, NULL);
    lv_timer_set_repeat_count(cam_start_timer, 1);
}

static void leave_camera_screen(void) {
    set_battery_visible(true);
    if (!s_cam_ui_active) return;
    s_cam_ui_active = false;
    s_cam_tap_valid = false;
    cancel_pending_camera_start();
    camera_stop_recording();
    stop_camera_stream();
    if (rec_dot) lv_obj_add_flag(rec_dot, LV_OBJ_FLAG_HIDDEN);
}

static void toast_timer_cb(lv_timer_t * t) {
    lv_obj_t * o = (lv_obj_t *)lv_timer_get_user_data(t);
    if (o) lv_obj_delete(o);
}

static void show_toast(const char * msg) {
    lv_obj_t * o = lv_label_create(lv_layer_top());
    lv_obj_set_width(o, 330);
    lv_obj_set_style_text_font(o, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(o, lv_color_white(), 0);
    lv_obj_set_style_text_align(o, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_bg_color(o, lv_color_make(190, 40, 40), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(o, 18, 0);
    lv_obj_set_style_pad_all(o, 16, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    lv_label_set_text(o, msg);
    lv_obj_align(o, LV_ALIGN_CENTER, 0, 0);

    lv_timer_t * t = lv_timer_create(toast_timer_cb, 2500, o);
    lv_timer_set_repeat_count(t, 1);
}

void action_open_clock(lv_event_t * e) {
    (void)e;
    vlog_trace("UI", "launcher: Clock tapped");
    lv_obj_set_tile(tv, tile_clock, LV_ANIM_ON);
}

void action_open_settings(lv_event_t * e) {
    (void)e;
    vlog_trace("UI", "launcher: Settings tapped");
    lv_obj_set_tile(tv, tile_settings, LV_ANIM_ON);
}

void action_camera(lv_event_t * e) {
    (void)e;
    vlog_trace("UI", "launcher: Camera tapped");
    lv_obj_set_tile(tv, tile_camera, LV_ANIM_OFF);
    enter_camera_screen();
}

void action_tools(lv_event_t * e) {
    (void)e;
    vlog_trace("UI", "launcher: Files/Tools tapped");
    if (mount_sd_card()) {
        lv_obj_set_tile(tv, tile_tools, LV_ANIM_OFF);
        s_tools_open = true;
        start_file_explorer();
        schedule_full_repaint(150);
    } else {
        ESP_LOGE("UI", "SD Card Mount Failed. Aborting Tools App entry.");
        show_toast("SD card not found\nInsert a FAT32 card");
    }
}

void action_custom_action(lv_event_t * e) {
    (void)e;
}

static void btn_back_settings_cb(lv_event_t * e) {
    (void)e;
    lv_obj_set_tile(tv, tile_launcher, LV_ANIM_ON);
}

static void btn_flash_cb(lv_event_t * e) {
    (void)e;
    vlog_trace("UI", "Settings: Flash tapped -> restart into the bootloader");
    usb_console_request_bootloader();       // shows "Flash mode", then restarts into the ROM download mode
}

// Shut down: first tap arms the button ("Tap again to confirm", red), a second tap within 3 s powers the watch off.
static lv_obj_t   * lbl_shutdown = NULL;
static lv_timer_t * s_shutdown_timer = NULL;
static bool         s_shutdown_armed = false;

static void shutdown_disarm_cb(lv_timer_t * t) {
    (void)t;
    s_shutdown_timer = NULL;                 // one-shot: LVGL deletes the timer itself after this call
    s_shutdown_armed = false;
    if (lbl_shutdown) lv_label_set_text(lbl_shutdown, LV_SYMBOL_POWER " Shut down");
}

static void btn_shutdown_cb(lv_event_t * e) {
    (void)e;
    if (!s_shutdown_armed) {
        s_shutdown_armed = true;
        if (lbl_shutdown) lv_label_set_text(lbl_shutdown, "Tap again to confirm");
        if (s_shutdown_timer) lv_timer_delete(s_shutdown_timer);
        s_shutdown_timer = lv_timer_create(shutdown_disarm_cb, 3000, NULL);
        lv_timer_set_repeat_count(s_shutdown_timer, 1);
        return;
    }
    if (s_shutdown_timer) { lv_timer_delete(s_shutdown_timer); s_shutdown_timer = NULL; }
    s_shutdown_armed = false;
    if (lbl_shutdown) lv_label_set_text(lbl_shutdown, "Shutting down...");
    s_shutdown_timer = lv_timer_create(shutdown_disarm_cb, 6000, NULL);   // only fires if the PMU kept power (USB): label resets
    lv_timer_set_repeat_count(s_shutdown_timer, 1);
    vlog_trace("UI", "Settings: Shut down confirmed -> PMU power off");
    watch_shutdown();
}

static void btn_back_tools_cb(lv_event_t * e) {
    (void)e;
    vlog_trace("UI", "Files: Close button");
    s_tools_open = false;
    close_file_explorer();
    lv_obj_set_tile(tv, tile_launcher, LV_ANIM_OFF);
    schedule_full_repaint(150);
}

// Tap on the clock face: straight to the home screen, no scroll animation.
static void tile_clock_click_cb(lv_event_t * e) {
    (void)e;
    lv_obj_set_tile(tv, tile_launcher, LV_ANIM_OFF);
}

static void tv_value_changed_cb(lv_event_t * e) {
    (void)e;
    lv_obj_t * act = lv_tileview_get_tile_active(tv);
    phone_link_status_changed();            // phone app: which screen is showing
    if (act == tile_camera) {
        if (s_tools_open) {
            s_tools_open = false;
            close_file_explorer();
        }
        enter_camera_screen();
    } else {
        leave_camera_screen();
        if (act == tile_tools && !s_tools_open) {
            if (mount_sd_card()) {
                s_tools_open = true;
                start_file_explorer();
            }
        } else if (act != tile_tools && s_tools_open) {
            s_tools_open = false;
            close_file_explorer();
        }
    }
}

static void camera_touch_cb(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_PRESSED && code != LV_EVENT_RELEASED && code != LV_EVENT_PRESS_LOST) return;

    lv_indev_t * in = lv_indev_active();
    if (!in) return;
    lv_point_t p;
    lv_indev_get_point(in, &p);

    if (code == LV_EVENT_PRESSED) {
        s_cam_press = p;
        s_cam_press_ms = lv_tick_get();
        return;
    }

    int dx = p.x - s_cam_press.x;
    int dy = p.y - s_cam_press.y;

    if (dy >= 70 && dy > 2 * abs(dx)) {
        s_cam_tap_valid = false;
        camera_toggle_vflip();
        if (canvas) lv_obj_invalidate(canvas);
        return;
    }

    if (code == LV_EVENT_PRESS_LOST) {
        s_cam_tap_valid = false;
        return;
    }

    if (abs(dx) <= 25 && abs(dy) <= 25 && lv_tick_elaps(s_cam_press_ms) <= 400) {
        uint32_t now = lv_tick_get();
        if (s_cam_tap_valid && lv_tick_diff(now, s_cam_tap_ms) < 400 &&
            abs(p.x - s_cam_tap_pt.x) + abs(p.y - s_cam_tap_pt.y) < 60) {
            s_cam_tap_valid = false;
            save_photo_to_sd();
        } else {
            s_cam_tap_valid = true;
            s_cam_tap_ms = now;
            s_cam_tap_pt = p;
        }
    } else {
        s_cam_tap_valid = false;
    }
}

void trigger_return_home(void) {
    if (bsp_display_lock(1000)) {
        lv_obj_t * launcher_scr = lv_obj_get_screen(tv);
        if (lv_screen_active() != launcher_scr) {
            lv_scr_load_anim(launcher_scr, LV_SCR_LOAD_ANIM_FADE_IN, 200, 0, false);
        }
        leave_camera_screen();
        if (s_tools_open) {
            s_tools_open = false;
            close_file_explorer();
        }
        lv_obj_set_tile(tv, tile_launcher, LV_ANIM_OFF);
        schedule_full_repaint(150);
        bsp_display_unlock();
    }
}

static const uint16_t SCREEN_TIMEOUTS_S[] = { 15, 30, 60, 300, 0 };
#define N_SCREEN_TIMEOUTS ((uint8_t)(sizeof(SCREEN_TIMEOUTS_S) / sizeof(SCREEN_TIMEOUTS_S[0])))
static uint8_t s_timeout_idx = 1;          // default 30 s (power saving); a saved choice overrides it

static void load_screen_timeout(void) {
    nvs_handle_t h;
    uint8_t idx = 0;
    if (nvs_open("smartwatch", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, "scr_to", &idx) == ESP_OK && idx < N_SCREEN_TIMEOUTS) s_timeout_idx = idx;
        nvs_close(h);
    }
}

static void save_screen_timeout(void) {
    nvs_handle_t h;
    if (nvs_open("smartwatch", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "scr_to", s_timeout_idx);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void timeout_label_refresh(void) {
    if (!lbl_timeout) return;
    uint16_t sec = SCREEN_TIMEOUTS_S[s_timeout_idx];
    if (sec == 0)      lv_label_set_text(lbl_timeout, "Screen off: Never");
    else if (sec < 60) lv_label_set_text_fmt(lbl_timeout, "Screen off: %u s", (unsigned)sec);
    else               lv_label_set_text_fmt(lbl_timeout, "Screen off: %u min", (unsigned)(sec / 60));
}

static void btn_timeout_cb(lv_event_t * e) {
    (void)e;
    s_timeout_idx = (uint8_t)((s_timeout_idx + 1) % N_SCREEN_TIMEOUTS);
    timeout_label_refresh();
    save_screen_timeout();
}

static lv_obj_t * vol_hud = NULL;
static lv_obj_t * vol_hud_icon = NULL;
static lv_obj_t * vol_hud_bar = NULL;
static lv_obj_t * vol_hud_pct = NULL;
static lv_timer_t * vol_hud_timer = NULL;

static void volume_label_refresh(void) {
    if (!lbl_volume) return;
    if (volume_is_muted()) lv_label_set_text(lbl_volume, LV_SYMBOL_MUTE " Muted");
    else                   lv_label_set_text_fmt(lbl_volume, LV_SYMBOL_VOLUME_MAX " Volume: %d%%", volume_get());
}

static void slider_volume_cb(lv_event_t * e) {
    lv_obj_t * sl = (lv_obj_t *)lv_event_get_target(e);
    volume_set(lv_slider_get_value(sl));
    volume_label_refresh();
}

static void vol_hud_timer_cb(lv_timer_t * t) {
    if (vol_hud) lv_obj_add_flag(vol_hud, LV_OBJ_FLAG_HIDDEN);
    lv_timer_pause(t);
}

static void vol_hud_create(void) {
    vol_hud = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(vol_hud);
    lv_obj_set_size(vol_hud, 300, 60);
    lv_obj_set_style_bg_color(vol_hud, lv_color_make(35, 35, 35), 0);
    lv_obj_set_style_bg_opa(vol_hud, LV_OPA_90, 0);
    lv_obj_set_style_radius(vol_hud, 30, 0);
    lv_obj_remove_flag(vol_hud, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(vol_hud, LV_ALIGN_BOTTOM_MID, 0, -50);

    vol_hud_icon = lv_label_create(vol_hud);
    lv_obj_set_style_text_font(vol_hud_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(vol_hud_icon, lv_color_white(), 0);
    lv_obj_align(vol_hud_icon, LV_ALIGN_LEFT_MID, 22, 0);

    vol_hud_bar = lv_bar_create(vol_hud);
    lv_obj_set_size(vol_hud_bar, 140, 10);
    lv_bar_set_range(vol_hud_bar, 0, 100);
    lv_obj_align(vol_hud_bar, LV_ALIGN_CENTER, -5, 0);

    vol_hud_pct = lv_label_create(vol_hud);
    lv_obj_set_style_text_font(vol_hud_pct, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(vol_hud_pct, lv_color_white(), 0);
    lv_obj_align(vol_hud_pct, LV_ALIGN_RIGHT_MID, -18, 0);

    lv_obj_add_flag(vol_hud, LV_OBJ_FLAG_HIDDEN);
}

static void vol_hud_show(void) {
    if (!vol_hud) vol_hud_create();
    bool muted = volume_is_muted();
    int v = volume_get();
    lv_label_set_text(vol_hud_icon, (muted || v == 0) ? LV_SYMBOL_MUTE
                                   : (v < 50 ? LV_SYMBOL_VOLUME_MID : LV_SYMBOL_VOLUME_MAX));
    lv_bar_set_value(vol_hud_bar, muted ? 0 : v, LV_ANIM_OFF);
    if (muted) lv_label_set_text(vol_hud_pct, "Mute");
    else       lv_label_set_text_fmt(vol_hud_pct, "%d%%", v);
    lv_obj_remove_flag(vol_hud, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(vol_hud);

    if (!vol_hud_timer) {
        vol_hud_timer = lv_timer_create(vol_hud_timer_cb, 1500, NULL);
    } else {
        lv_timer_reset(vol_hud_timer);
        lv_timer_resume(vol_hud_timer);
    }
}

void ui_notify_volume_changed(void) {
    if (!bsp_display_lock(200)) return;
    if (slider_volume) lv_slider_set_value(slider_volume, volume_get(), LV_ANIM_OFF);
    volume_label_refresh();
    if (is_screen_on) vol_hud_show();
    bsp_display_unlock();
}

void ui_user_activity(void) {
    if (bsp_display_lock(100)) {
        lv_display_trigger_activity(lv_display_get_default());
        bsp_display_unlock();
    }
}

void ui_full_repaint(void) {
    if (!bsp_display_lock(200)) return;
    lv_obj_invalidate(lv_screen_active());
    schedule_full_repaint(300);
    bsp_display_unlock();
}

void ui_set_input_enabled(bool on) {
    if (!bsp_display_lock(200)) return;
    for (lv_indev_t * i = lv_indev_get_next(NULL); i; i = lv_indev_get_next(i)) {
        lv_indev_enable(i, on);
    }
    bsp_display_unlock();
}

// ---------------------------------------------------------------------------
// Power-button screens: brightness (3 clicks) and the charging display (screen "off" while on a charger)
// ---------------------------------------------------------------------------
bool ui_is_launcher_home(void) {
    if (!tv || !bsp_display_lock(500)) return false;
    bool home = (lv_tileview_get_tile_active(tv) == tile_launcher) && !ap_overlay && !apps_active();
    bsp_display_unlock();
    return home;
}

bool ui_is_clock_face(void) {
    if (!tv || !bsp_display_lock(500)) return false;
    bool clk = (lv_tileview_get_tile_active(tv) == tile_clock) && !ap_overlay && !apps_active();
    bsp_display_unlock();
    return clk;
}

bool ui_is_home_or_clock(void) {
    if (!tv || !bsp_display_lock(500)) return false;
    lv_obj_t * act = lv_tileview_get_tile_active(tv);
    bool home = (act == tile_clock) || (act == tile_launcher && !ap_overlay && !apps_active());
    bsp_display_unlock();
    return home;
}

// --- brightness screen ---
#define BR_IDLE_MS 2000
static lv_obj_t   * br_root = NULL;
static lv_obj_t   * br_slider = NULL;
static lv_obj_t   * br_val = NULL;
static lv_timer_t * br_timer = NULL;
static uint32_t     br_last_tick = 0;

static void br_apply(int v) {
    if (v < BRIGHTNESS_MIN) v = BRIGHTNESS_MIN;
    if (v > BRIGHTNESS_MAX) v = BRIGHTNESS_MAX;
    brightness_set(v, true);
    if (br_slider) lv_slider_set_value(br_slider, v, LV_ANIM_OFF);
    if (br_val) lv_label_set_text_fmt(br_val, "%d%%", v);
    br_last_tick = lv_tick_get();
}

static void br_slider_cb(lv_event_t * e) {
    (void)e;
    br_apply((int)lv_slider_get_value(br_slider));
}

static void br_step_cb(lv_event_t * e) {
    br_apply(brightness_get() + (int)(intptr_t)lv_event_get_user_data(e));
}

static void br_preset_cb(lv_event_t * e) {
    br_apply((int)(intptr_t)lv_event_get_user_data(e));
}

static bool br_finger_down(void) {
    for (lv_indev_t * i = lv_indev_get_next(NULL); i; i = lv_indev_get_next(i)) {
        if (lv_indev_get_type(i) == LV_INDEV_TYPE_POINTER && lv_indev_get_state(i) == LV_INDEV_STATE_PRESSED) return true;
    }
    return false;
}

bool ui_brightness_screen_active(void) { return br_root != NULL; }

void ui_brightness_screen_hide(void) {
    if (!br_root) return;
    if (!bsp_display_lock(1000)) return;
    if (br_timer) lv_timer_pause(br_timer);
    lv_obj_delete(br_root);
    br_root = NULL; br_slider = NULL; br_val = NULL;
    bsp_display_unlock();
}

static void br_timer_cb(lv_timer_t * t) {
    (void)t;
    if (!br_root) return;
    if (br_finger_down()) { br_last_tick = lv_tick_get(); return; }
    if (lv_tick_elaps(br_last_tick) >= BR_IDLE_MS) {
        ui_brightness_screen_hide();
        screen_set_on(false);                       // back to "screen off" (or the charging display)
    }
}

static lv_obj_t * br_arrow(lv_obj_t * parent, int x, const char * sym, int delta) {
    lv_obj_t * b = lv_button_create(parent);
    lv_obj_set_size(b, 80, 80);
    lv_obj_align(b, LV_ALIGN_TOP_LEFT, x, 211);
    lv_obj_set_style_bg_color(b, lv_color_make(40, 40, 46), 0);
    lv_obj_set_style_radius(b, 40, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_t * l = lv_label_create(b);
    lv_label_set_text(l, sym);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_center(l);
    lv_obj_add_event_cb(b, br_step_cb, LV_EVENT_CLICKED, (void *)(intptr_t)delta);
    lv_obj_add_event_cb(b, br_step_cb, LV_EVENT_LONG_PRESSED_REPEAT, (void *)(intptr_t)delta);   // hold = keep nudging
    return b;
}

void ui_brightness_screen_show(void) {
    if (br_root) return;
    if (!bsp_display_lock(1000)) return;
    br_root = lv_obj_create(lv_layer_sys());
    lv_obj_remove_style_all(br_root);
    lv_obj_set_size(br_root, LCD_H_RES, LCD_V_RES);
    lv_obj_set_style_bg_color(br_root, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(br_root, LV_OPA_COVER, 0);
    lv_obj_remove_flag(br_root, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(br_root, LV_OBJ_FLAG_CLICKABLE);              // swallow touches so nothing underneath reacts

    lv_obj_t * title = lv_label_create(br_root);
    lv_label_set_text(title, "Brightness");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(title, lv_color_make(150, 150, 150), 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 110);

    br_val = lv_label_create(br_root);
    lv_obj_set_style_text_font(br_val, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(br_val, lv_color_white(), 0);
    lv_obj_align(br_val, LV_ALIGN_TOP_MID, 0, 150);

    br_arrow(br_root, 15, LV_SYMBOL_LEFT, -1);
    br_arrow(br_root, 315, LV_SYMBOL_RIGHT, +1);

    br_slider = lv_slider_create(br_root);
    lv_slider_set_range(br_slider, BRIGHTNESS_MIN, BRIGHTNESS_MAX);
    lv_obj_set_size(br_slider, 200, 18);
    lv_obj_align(br_slider, LV_ALIGN_TOP_LEFT, 105, 242);
    lv_obj_set_style_bg_color(br_slider, lv_color_make(50, 50, 56), LV_PART_MAIN);
    lv_obj_set_style_bg_color(br_slider, lv_color_make(255, 190, 0), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(br_slider, lv_color_white(), LV_PART_KNOB);
    lv_obj_add_event_cb(br_slider, br_slider_cb, LV_EVENT_VALUE_CHANGED, NULL);

    // Quick presets: 5 / 25 / 50 / 70 / 100 %
    static const int PRESETS[5] = { 5, 25, 50, 70, 100 };
    for (int i = 0; i < 5; i++) {
        lv_obj_t * pb = lv_button_create(br_root);
        lv_obj_set_size(pb, 70, 54);
        lv_obj_align(pb, LV_ALIGN_TOP_LEFT, 14 + i * 78, 330);
        lv_obj_set_style_bg_color(pb, lv_color_make(40, 40, 46), 0);
        lv_obj_set_style_radius(pb, 27, 0);
        lv_obj_set_style_shadow_width(pb, 0, 0);
        lv_obj_t * pl = lv_label_create(pb);
        lv_label_set_text_fmt(pl, "%d%%", PRESETS[i]);
        lv_obj_set_style_text_font(pl, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(pl, lv_color_white(), 0);
        lv_obj_center(pl);
        lv_obj_add_event_cb(pb, br_preset_cb, LV_EVENT_CLICKED, (void *)(intptr_t)PRESETS[i]);
    }

    int v = brightness_get();
    lv_slider_set_value(br_slider, v, LV_ANIM_OFF);
    lv_label_set_text_fmt(br_val, "%d%%", v);
    br_last_tick = lv_tick_get();
    if (!br_timer) br_timer = lv_timer_create(br_timer_cb, 100, NULL);
    lv_timer_resume(br_timer);
    lv_display_trigger_activity(lv_display_get_default());
    bsp_display_unlock();
}

// --- charging display ---
static lv_obj_t   * ch_root = NULL;
static lv_obj_t   * ch_arc = NULL;
static lv_obj_t   * ch_pct = NULL;
static lv_obj_t   * ch_icon = NULL;
static lv_timer_t * ch_timer = NULL;

bool ui_charge_screen_active(void) { return ch_root != NULL; }

static void ch_update(void) {
    if (!ch_root) return;
    static int last = -1;
    int p = battery_percent_shown();                           // the same number the top-right icon shows
    if (p < 0) p = (last >= 0) ? last : 0;                     // I2C hiccup: keep the last value
    last = p;
    lv_color_t col = (p >= 50) ? lv_color_make(0, 220, 90)     // green
                   : (p >= 20) ? lv_color_make(255, 150, 0)    // orange
                               : lv_color_make(255, 50, 50);   // red
    lv_arc_set_value(ch_arc, p);
    lv_obj_set_style_arc_color(ch_arc, col, LV_PART_INDICATOR);
    lv_obj_set_style_text_color(ch_icon, col, 0);
    lv_label_set_text_fmt(ch_pct, "%d%%", p);
}

static void ch_timer_cb(lv_timer_t * t) { (void)t; ch_update(); }

void ui_charge_screen_show(bool on) {
    if (on == (ch_root != NULL)) return;
    if (!bsp_display_lock(1000)) return;
    if (!on) {
        if (ch_timer) lv_timer_pause(ch_timer);
        lv_obj_delete(ch_root);
        ch_root = NULL; ch_arc = NULL; ch_pct = NULL; ch_icon = NULL;
        bsp_display_unlock();
        return;
    }
    ch_root = lv_obj_create(lv_layer_sys());
    lv_obj_remove_style_all(ch_root);
    lv_obj_set_size(ch_root, LCD_H_RES, LCD_V_RES);
    lv_obj_set_style_bg_color(ch_root, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(ch_root, LV_OPA_COVER, 0);
    lv_obj_remove_flag(ch_root, LV_OBJ_FLAG_SCROLLABLE);

    ch_arc = lv_arc_create(ch_root);
    lv_obj_set_size(ch_arc, 330, 330);
    lv_obj_center(ch_arc);
    lv_arc_set_rotation(ch_arc, 270);                          // start at 12 o'clock
    lv_arc_set_bg_angles(ch_arc, 0, 360);
    lv_arc_set_range(ch_arc, 0, 100);
    lv_obj_remove_style(ch_arc, NULL, LV_PART_KNOB);
    lv_obj_remove_flag(ch_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_opa(ch_arc, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(ch_arc, 0, 0);
    lv_obj_set_style_arc_width(ch_arc, 24, LV_PART_MAIN);
    lv_obj_set_style_arc_color(ch_arc, lv_color_make(34, 34, 38), LV_PART_MAIN);
    lv_obj_set_style_arc_width(ch_arc, 24, LV_PART_INDICATOR);
    lv_obj_set_style_arc_rounded(ch_arc, true, LV_PART_INDICATOR);

    ch_icon = lv_label_create(ch_root);
    lv_label_set_text(ch_icon, LV_SYMBOL_CHARGE);
    lv_obj_set_style_text_font(ch_icon, &lv_font_montserrat_32, 0);
    lv_obj_align(ch_icon, LV_ALIGN_CENTER, 0, -38);

    ch_pct = lv_label_create(ch_root);
    lv_obj_set_style_text_font(ch_pct, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(ch_pct, lv_color_white(), 0);
    lv_obj_align(ch_pct, LV_ALIGN_CENTER, 0, 18);

    ch_update();
    if (!ch_timer) ch_timer = lv_timer_create(ch_timer_cb, 1000, NULL);
    lv_timer_resume(ch_timer);
    bsp_display_unlock();
}

void ui_navigate_back(void) {
    if (!bsp_display_lock(1000)) return;

    lv_obj_t * act = lv_tileview_get_tile_active(tv);
    if (apps_back()) {
        /* Recorder / Hand / Car / Servo closed */
    } else if (ap_overlay) {
        lv_obj_delete(ap_overlay);
        ap_overlay = NULL;
    } else if (act == tile_tools) {
        if (!file_explorer_back()) {
            s_tools_open = false;
            close_file_explorer();
            lv_obj_set_tile(tv, tile_launcher, LV_ANIM_OFF);
            schedule_full_repaint(150);
        }
    } else if (act == tile_camera) {
        leave_camera_screen();
        lv_obj_set_tile(tv, tile_launcher, LV_ANIM_OFF);
        schedule_full_repaint(150);
    } else if (act == tile_settings || act == tile_clock) {
        lv_obj_set_tile(tv, tile_launcher, LV_ANIM_ON);
    }

    bsp_display_unlock();
}

static void update_wifi_toggle_button_ui(void) {
    if (is_wifi_enabled()) {
        lv_obj_set_style_bg_color(btn_wifi_toggle, lv_color_make(0, 150, 255), 0);
        lv_label_set_text(lbl_wifi_toggle, LV_SYMBOL_WIFI " Wi-Fi: ON");
    } else {
        lv_obj_set_style_bg_color(btn_wifi_toggle, lv_color_make(80, 80, 80), 0);
        lv_label_set_text(lbl_wifi_toggle, LV_SYMBOL_WIFI " Wi-Fi: OFF");
    }
}

static void btn_wifi_toggle_cb(lv_event_t * e) {
    (void)e;
    toggle_wifi();
    update_wifi_toggle_button_ui();
}

static void update_bt_toggle_button_ui(void) {
    if (phone_link_bt_enabled()) {
        lv_obj_set_style_bg_color(btn_bt_toggle, lv_color_make(0, 150, 255), 0);
        lv_label_set_text(lbl_bt_toggle, LV_SYMBOL_BLUETOOTH " Bluetooth: ON");
    } else {
        lv_obj_set_style_bg_color(btn_bt_toggle, lv_color_make(80, 80, 80), 0);
        lv_label_set_text(lbl_bt_toggle, LV_SYMBOL_BLUETOOTH " Bluetooth: OFF");
    }
}

static void btn_bt_toggle_cb(lv_event_t * e) {
    (void)e;
    if (phone_link_bt_busy()) return;                 // the previous switch is still finishing
    phone_link_bt_set(!phone_link_bt_enabled());
    update_bt_toggle_button_ui();
}

static void update_psave_button_ui(void) {
    if (power_saving_enabled()) {
        lv_obj_set_style_bg_color(btn_psave, lv_color_make(0, 150, 80), 0);
        lv_label_set_text(lbl_psave, LV_SYMBOL_CHARGE " Power saving: ON");
    } else {
        lv_obj_set_style_bg_color(btn_psave, lv_color_make(80, 80, 80), 0);
        lv_label_set_text(lbl_psave, LV_SYMBOL_CHARGE " Power saving: OFF");
    }
}

static void btn_psave_cb(lv_event_t * e) {
    (void)e;
    power_saving_set(!power_saving_enabled());
    phone_link_power_changed();
    update_psave_button_ui();
}

static void update_beepscr_button_ui(void) {
    if (!btn_beepscr || !lbl_beepscr) return;
    if (beeper_overlay_enabled()) {
        lv_obj_set_style_bg_color(btn_beepscr, lv_color_make(0, 150, 80), 0);
        lv_label_set_text(lbl_beepscr, LV_SYMBOL_BELL " Beep screen: ON");
    } else {
        lv_obj_set_style_bg_color(btn_beepscr, lv_color_make(80, 80, 80), 0);
        lv_label_set_text(lbl_beepscr, LV_SYMBOL_BELL " Beep screen: OFF");
    }
}

static void btn_beepscr_cb(lv_event_t * e) {
    (void)e;
    beeper_overlay_set(!beeper_overlay_enabled());     // saved in NVS; the phone app sees it in the status ("bo")
    update_beepscr_button_ui();
    phone_link_status_changed();
}

static void btn_ap_mode_cb(lv_event_t * e) {
    (void)e;
    if (ap_overlay) return;
    if (!ap_started) { start_ap_mode_task(); ap_started = true; }
    ap_overlay = lv_obj_create(lv_screen_active());
    lv_obj_remove_style_all(ap_overlay);
    lv_obj_set_size(ap_overlay, LCD_H_RES, LCD_V_RES);
    lv_obj_set_style_bg_color(ap_overlay, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(ap_overlay, LV_OPA_COVER, 0);

    lv_obj_t * lbl = lv_label_create(ap_overlay);
    lv_label_set_text(lbl, "Network Setup\n\nSSID: Smartwatch_AP\nPass: 12345678\n\nConnect on your phone\nto configure Wi-Fi.\n\n(Power button = back)");
    lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
    lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_20, 0);
    lv_obj_align(lbl, LV_ALIGN_CENTER, 0, 15);
}

#define BATT_BODY_W    28
#define BATT_BODY_H    14
#define BATT_BORDER    2
#define BATT_FILL_MAXW (BATT_BODY_W - 2 * BATT_BORDER)

static void create_battery_indicator(void) {
    batt_cont = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(batt_cont);
    lv_obj_set_size(batt_cont, 110, 26);
    lv_obj_remove_flag(batt_cont, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(batt_cont, LV_ALIGN_TOP_RIGHT, -46, 16);

    batt_tip = lv_obj_create(batt_cont);
    lv_obj_remove_style_all(batt_tip);
    lv_obj_set_size(batt_tip, 3, 6);
    lv_obj_set_style_bg_opa(batt_tip, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(batt_tip, lv_color_white(), 0);
    lv_obj_remove_flag(batt_tip, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(batt_tip, LV_ALIGN_RIGHT_MID, 0, 0);

    batt_body = lv_obj_create(batt_cont);
    lv_obj_remove_style_all(batt_body);
    lv_obj_set_size(batt_body, BATT_BODY_W, BATT_BODY_H);
    lv_obj_set_style_bg_opa(batt_body, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(batt_body, BATT_BORDER, 0);
    lv_obj_set_style_border_color(batt_body, lv_color_white(), 0);
    lv_obj_set_style_radius(batt_body, 3, 0);
    lv_obj_remove_flag(batt_body, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(batt_body, LV_ALIGN_RIGHT_MID, -3, 0);

    batt_fill = lv_obj_create(batt_body);
    lv_obj_remove_style_all(batt_fill);
    lv_obj_set_size(batt_fill, 2, BATT_BODY_H - 2 * BATT_BORDER);
    lv_obj_set_style_bg_opa(batt_fill, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(batt_fill, lv_color_white(), 0);
    lv_obj_set_style_radius(batt_fill, 1, 0);
    lv_obj_remove_flag(batt_fill, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(batt_fill, LV_ALIGN_LEFT_MID, 0, 0);

    lbl_battery = lv_label_create(batt_cont);
    lv_obj_set_style_text_font(lbl_battery, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(lbl_battery, lv_color_white(), 0);
    lv_label_set_text(lbl_battery, "--%");
    lv_obj_align(lbl_battery, LV_ALIGN_RIGHT_MID, -(3 + BATT_BODY_W + 6), 0);
}

static void update_battery_indicator(const battery_status_t * st) {
    if (!lbl_battery) return;

    static int last_pct = -2;
    static int last_state = -1;
    int pct = st->present ? st->percent : -1;
    int state = (!st->present) ? (st->vbus_good ? 3 : 4)
              : (st->charging || st->charge_done) ? 2 : (pct <= 10 ? 1 : 0);
    if (pct == last_pct && state == last_state) return;
    last_pct = pct; last_state = state;

    lv_color_t col;
    switch (state) {
        case 2:  col = lv_color_make(0, 220, 90);   break;
        case 1:  col = lv_color_make(255, 50, 50);  break;
        case 3:
        case 4:  col = lv_color_make(150, 150, 150); break;
        default: col = (pct <= 20) ? lv_color_make(255, 170, 0) : lv_color_white(); break;
    }

    char b[16];
    if (st->present && pct >= 0)  snprintf(b, sizeof(b), "%d%%", pct);
    else if (state == 3)          snprintf(b, sizeof(b), "USB");
    else                          snprintf(b, sizeof(b), "--%%");
    lv_label_set_text(lbl_battery, b);
    lv_obj_set_style_text_color(lbl_battery, col, 0);

    int fill_w = (pct <= 0) ? 0 : (BATT_FILL_MAXW * pct) / 100;
    if (pct > 0 && fill_w < 2) fill_w = 2;
    lv_obj_set_width(batt_fill, fill_w > 0 ? fill_w : 1);
    if (fill_w == 0) lv_obj_add_flag(batt_fill, LV_OBJ_FLAG_HIDDEN);
    else             lv_obj_remove_flag(batt_fill, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_bg_color(batt_fill, col, 0);
    lv_obj_set_style_border_color(batt_body, col, 0);
    lv_obj_set_style_bg_color(batt_tip, col, 0);
}

// Writes the current time into the clock digits (and rebuilds the digit outline when the text changed). LVGL lock held.
// Called by the 50 ms poll timer while the screen is on, and by ui_clock_refresh_now() right before the screen is
// switched on: while the screen is off LVGL's timers are stopped, so without that the digits would still show the
// time of the moment the screen went dark for the first frames after waking.
static void clock_labels_update(void) {
    time_t now; struct tm timeinfo; time(&now); localtime_r(&now, &timeinfo);
    char h[8], m[8]; snprintf(h, sizeof(h), "%d", timeinfo.tm_hour); snprintf(m, sizeof(m), "%02d", timeinfo.tm_min);
    static char last_h[8] = "", last_m[8] = "";
    bool clock_text_changed = false;
    if (label_clock_hours && strcmp(h, last_h) != 0) {
        lv_label_set_text(label_clock_hours, h); snprintf(last_h, sizeof(last_h), "%s", h); clock_text_changed = true;
    }
    if (label_clock_minutes && strcmp(m, last_m) != 0) {
        lv_label_set_text(label_clock_minutes, m); snprintf(last_m, sizeof(last_m), "%s", m); clock_text_changed = true;
    }
    if (clock_text_changed) clock_outline_refresh(false);     // rebuild the digit outline for the new time
}

void ui_clock_refresh_now(void) {
    if (!bsp_display_lock(300)) return;
    clock_labels_update();
    bsp_display_unlock();
}

static void hardware_poll_timer_cb(lv_timer_t * timer) {
    (void)timer;
    uint16_t timeout_s = SCREEN_TIMEOUTS_S[s_timeout_idx];
    if (is_screen_on && timeout_s != 0 && !is_camera_connected() && !camera_is_recording() &&
        !file_explorer_media_active() && !ap_overlay && !apps_keep_screen_on() && get_reboot_timer() < 0 &&
        lv_display_get_inactive_time(lv_display_get_default()) > (uint32_t)timeout_s * 1000u) {
        screen_set_on(false);
    }

    static uint32_t heap_ticks = 0;
    if (++heap_ticks >= 100) {
        heap_ticks = 0;
        ESP_LOGI("HEAP", "internal free %u (largest %u, DMA largest %u) | PSRAM free %u | dropped flushes %u",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                 (unsigned)display_guard_error_count());
    }

    if (!is_screen_on) return;

    if (display_guard_take_repaint()) lv_obj_invalidate(lv_screen_active());

    clock_labels_update();

    int r_timer = get_reboot_timer();
    if (r_timer >= 0) {
        if (!reboot_overlay) {
            reboot_overlay = lv_obj_create(lv_screen_active());
            lv_obj_remove_style_all(reboot_overlay);
            lv_obj_set_size(reboot_overlay, LCD_H_RES, LCD_V_RES);
            lv_obj_set_style_bg_color(reboot_overlay, lv_color_black(), 0);
            lv_obj_set_style_bg_opa(reboot_overlay, LV_OPA_COVER, 0);
            lv_obj_t * l = lv_label_create(reboot_overlay);
            lv_obj_set_style_text_color(l, lv_color_white(), 0);
            lv_obj_set_style_text_font(l, &lv_font_montserrat_32, 0);
            lv_obj_center(l);
        }
        if (r_timer == 0) esp_restart();
        char buf[64]; snprintf(buf, sizeof(buf), "Connecting...\nRebooting in %ds", r_timer);
        lv_label_set_text(lv_obj_get_child(reboot_overlay, 0), buf);
        lv_obj_set_style_text_align(lv_obj_get_child(reboot_overlay, 0), LV_TEXT_ALIGN_CENTER, 0);
        decrement_reboot_timer();
    }

    static battery_tracker_t my_battery = {
        .alpha = 0.05f,
        .filtered_voltage = 0.0f,
        .is_initialized = false
    };
    static battery_status_t batt_status = { .percent = -1 };
    static uint32_t battery_ticks_to_poll = 0;

    if (battery_ticks_to_poll == 0) {
        battery_status_t fresh;
        if (battery_poll(&my_battery, &fresh)) batt_status = fresh;
        update_battery_indicator(&batt_status);
        battery_ticks_to_poll = 40;                 // every 2 s; battery.c moves the shown value one point at a time
    }
    battery_ticks_to_poll--;

    if (lbl_wifi) lv_label_set_text(lbl_wifi, get_wifi_connected_status() ? LV_SYMBOL_WIFI : "");

    if (is_camera_connected()) {
        if (lbl_cam_status && !lv_obj_has_flag(lbl_cam_status, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_add_flag(lbl_cam_status, LV_OBJ_FLAG_HIDDEN);
        }
        if (canvas && lv_obj_has_flag(canvas, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_remove_flag(canvas, LV_OBJ_FLAG_HIDDEN);
            if (rec_dot) lv_obj_move_foreground(rec_dot);
        }
    } else {
        if (canvas && !lv_obj_has_flag(canvas, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_add_flag(canvas, LV_OBJ_FLAG_HIDDEN);
            if (lbl_cam_status) {
                lv_label_set_text(lbl_cam_status, "Searching for Cam...");
                lv_obj_remove_flag(lbl_cam_status, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    if (rec_dot) {
        static int rec_blink_ticks = 0;
        static bool rec_dot_vis = true;
        static bool last_rec_state = false;
        bool rec = s_cam_ui_active && camera_is_recording();
        if (rec) {
            if (!last_rec_state) {
                rec_blink_ticks = 0;
                rec_dot_vis = true;
                lv_obj_move_foreground(rec_dot);
                lv_obj_remove_flag(rec_dot, LV_OBJ_FLAG_HIDDEN);
            } else if (++rec_blink_ticks >= 10) {
                rec_blink_ticks = 0;
                rec_dot_vis = !rec_dot_vis;
                if (rec_dot_vis) lv_obj_remove_flag(rec_dot, LV_OBJ_FLAG_HIDDEN);
                else             lv_obj_add_flag(rec_dot, LV_OBJ_FLAG_HIDDEN);
            }
        } else if (last_rec_state || !lv_obj_has_flag(rec_dot, LV_OBJ_FLAG_HIDDEN)) {
            rec_blink_ticks = 0;
            rec_dot_vis = true;
            lv_obj_add_flag(rec_dot, LV_OBJ_FLAG_HIDDEN);
        }
        last_rec_state = rec;
    }

    if (canvas != NULL && new_frame_ready) {
        if (bsp_display_lock(100)) {
            if (camera_render_frame()) lv_obj_invalidate(canvas);
            bsp_display_unlock();
        }
    }

}

void build_ui(void) {
    display_guard_init();
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (bus == NULL) {
        bsp_i2c_init();
        bus = bsp_i2c_get_handle();
    }

    if (bus != NULL) {
        axp2101_init_pmu(bus);
        init_pcf85063_rtc(bus);
    }

    volume_init();
    audio_hw_init();
    load_screen_timeout();
    init_hardware_button();

    lv_display_t * disp = lv_display_get_default();
    if (disp) {
        lv_theme_t * theme = lv_theme_default_init(disp, lv_palette_main(LV_PALETTE_BLUE),
                                                   lv_palette_main(LV_PALETTE_RED), true, LV_FONT_DEFAULT);
        if (theme) lv_display_set_theme(disp, theme);
    }

    lv_obj_t * scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_text_color(scr, lv_color_white(), 0);

    tv = lv_tileview_create(scr);
    lv_obj_set_size(tv, LCD_H_RES, LCD_V_RES);
    lv_obj_set_scrollbar_mode(tv, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_bg_color(tv, lv_color_black(), 0);
    lv_obj_add_event_cb(tv, tv_value_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);

    tile_clock = lv_tileview_add_tile(tv, 0, 0, LV_DIR_LEFT | LV_DIR_RIGHT);
    lv_obj_set_style_bg_color(tile_clock, lv_color_black(), 0);
    lv_obj_set_style_pad_all(tile_clock, 0, 0);
    lv_obj_set_style_border_width(tile_clock, 0, 0);
    lv_obj_remove_flag(tile_clock, LV_OBJ_FLAG_SCROLLABLE);

    tile_launcher = lv_tileview_add_tile(tv, 1, 0, LV_DIR_LEFT | LV_DIR_RIGHT);
    lv_obj_set_style_bg_color(tile_launcher, lv_color_black(), 0);

    tile_settings = lv_tileview_add_tile(tv, 2, 0, LV_DIR_LEFT | LV_DIR_RIGHT);
    lv_obj_set_style_bg_color(tile_settings, lv_color_black(), 0);

    tile_camera = lv_tileview_add_tile(tv, 3, 0, LV_DIR_LEFT | LV_DIR_RIGHT);
    lv_obj_set_style_bg_color(tile_camera, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(tile_camera, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(tile_camera, 0, 0);
    lv_obj_set_style_border_width(tile_camera, 0, 0);
    lv_obj_remove_flag(tile_camera, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(tile_camera, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(tile_camera, camera_touch_cb, LV_EVENT_ALL, NULL);

    tile_tools = lv_tileview_add_tile(tv, 4, 0, LV_DIR_LEFT | LV_DIR_RIGHT);
    lv_obj_set_style_bg_color(tile_tools, lv_color_black(), 0);

    // --- CLOCK TILE ---
    clock_bg_img = lv_image_create(tile_clock);
    lv_obj_set_size(clock_bg_img, LCD_H_RES, LCD_V_RES);
    lv_obj_set_pos(clock_bg_img, 0, 0);
    lv_obj_remove_flag(clock_bg_img, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(clock_bg_img, LV_OBJ_FLAG_HIDDEN);

    label_clock_hours = lv_label_create(tile_clock);
    lv_obj_set_style_text_color(label_clock_hours, lv_color_make(0, 150, 255), 0);
    lv_obj_set_style_text_font(label_clock_hours, &arial_160, 0);
    lv_obj_align(label_clock_hours, LV_ALIGN_CENTER, 0, -110);

    label_clock_minutes = lv_label_create(tile_clock);
    lv_obj_set_style_text_color(label_clock_minutes, lv_color_white(), 0);
    lv_obj_set_style_text_font(label_clock_minutes, &arial_160, 0);
    lv_obj_align(label_clock_minutes, LV_ALIGN_CENTER, 0, 110);

    lv_obj_add_flag(tile_clock, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(tile_clock, tile_clock_click_cb, LV_EVENT_CLICKED, NULL);

    // --- LAUNCHER TILE ---
    launcher_icons_create(tile_launcher, action_open_clock, action_camera,
                          action_open_settings, action_tools,
                          apps_open_recorder, apps_open_hand, apps_open_car, apps_open_servo);

    lbl_wifi = lv_label_create(tile_launcher);
    lv_obj_set_style_text_color(lbl_wifi, lv_color_white(), 0);
    lv_obj_align(lbl_wifi, LV_ALIGN_TOP_MID, -40, 20);

    // --- SETTINGS TILE ---
    // A tap on the empty space of the Settings tile does nothing (it used to jump back to the home screen).
    // Leave with the Back button, a swipe or the hardware button.

    lbl_volume = lv_label_create(tile_settings);
    lv_obj_set_style_text_font(lbl_volume, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(lbl_volume, lv_color_white(), 0);
    lv_obj_align(lbl_volume, LV_ALIGN_TOP_MID, 0, 62);

    slider_volume = lv_slider_create(tile_settings);
    lv_obj_set_size(slider_volume, 270, 14);
    lv_obj_align(slider_volume, LV_ALIGN_TOP_MID, 0, 108);
    lv_slider_set_range(slider_volume, 0, 100);
    lv_slider_set_value(slider_volume, volume_get(), LV_ANIM_OFF);
    lv_obj_set_ext_click_area(slider_volume, 22);
    lv_obj_remove_flag(slider_volume, LV_OBJ_FLAG_SCROLL_CHAIN_HOR);
    lv_obj_add_event_cb(slider_volume, slider_volume_cb, LV_EVENT_VALUE_CHANGED, NULL);
    volume_label_refresh();

    const int BH = 36, STEP = 38;                 // 9 buttons (incl. Back, Flash and Shut down) must fit under the volume slider (502 px)
    int by = 138;

    btn_wifi_toggle = lv_button_create(tile_settings);
    lv_obj_set_size(btn_wifi_toggle, 240, BH);
    lv_obj_align(btn_wifi_toggle, LV_ALIGN_TOP_MID, 0, by);
    lbl_wifi_toggle = lv_label_create(btn_wifi_toggle);
    lv_obj_set_style_text_color(lbl_wifi_toggle, lv_color_white(), 0);
    lv_obj_center(lbl_wifi_toggle);
    update_wifi_toggle_button_ui();
    lv_obj_add_event_cb(btn_wifi_toggle, btn_wifi_toggle_cb, LV_EVENT_CLICKED, NULL);
    by += STEP;

    btn_bt_toggle = lv_button_create(tile_settings);
    lv_obj_set_size(btn_bt_toggle, 240, BH);
    lv_obj_align(btn_bt_toggle, LV_ALIGN_TOP_MID, 0, by);
    lbl_bt_toggle = lv_label_create(btn_bt_toggle);
    lv_obj_set_style_text_color(lbl_bt_toggle, lv_color_white(), 0);
    lv_obj_center(lbl_bt_toggle);
    update_bt_toggle_button_ui();
    lv_obj_add_event_cb(btn_bt_toggle, btn_bt_toggle_cb, LV_EVENT_CLICKED, NULL);
    by += STEP;

    btn_psave = lv_button_create(tile_settings);
    lv_obj_set_size(btn_psave, 240, BH);
    lv_obj_align(btn_psave, LV_ALIGN_TOP_MID, 0, by);
    lbl_psave = lv_label_create(btn_psave);
    lv_obj_set_style_text_color(lbl_psave, lv_color_white(), 0);
    lv_obj_center(lbl_psave);
    update_psave_button_ui();
    lv_obj_add_event_cb(btn_psave, btn_psave_cb, LV_EVENT_CLICKED, NULL);
    by += STEP;

    btn_beepscr = lv_button_create(tile_settings);
    lv_obj_set_size(btn_beepscr, 240, BH);
    lv_obj_align(btn_beepscr, LV_ALIGN_TOP_MID, 0, by);
    lbl_beepscr = lv_label_create(btn_beepscr);
    lv_obj_set_style_text_color(lbl_beepscr, lv_color_white(), 0);
    lv_obj_center(lbl_beepscr);
    update_beepscr_button_ui();
    lv_obj_add_event_cb(btn_beepscr, btn_beepscr_cb, LV_EVENT_CLICKED, NULL);
    by += STEP;

    lv_obj_t * btn_timeout = lv_button_create(tile_settings);
    lv_obj_set_size(btn_timeout, 240, BH);
    lv_obj_set_style_bg_color(btn_timeout, lv_color_make(50, 50, 50), 0);
    lv_obj_align(btn_timeout, LV_ALIGN_TOP_MID, 0, by);
    lbl_timeout = lv_label_create(btn_timeout);
    lv_obj_set_style_text_color(lbl_timeout, lv_color_white(), 0);
    lv_obj_center(lbl_timeout);
    timeout_label_refresh();
    lv_obj_add_event_cb(btn_timeout, btn_timeout_cb, LV_EVENT_CLICKED, NULL);
    by += STEP;

    lv_obj_t * btn_ap = lv_button_create(tile_settings);
    lv_obj_set_size(btn_ap, 240, BH);
    lv_obj_set_style_bg_color(btn_ap, lv_color_make(50, 50, 50), 0);
    lv_obj_align(btn_ap, LV_ALIGN_TOP_MID, 0, by);

    lv_obj_t * lbl_ap = lv_label_create(btn_ap);
    lv_label_set_text(lbl_ap, LV_SYMBOL_SETTINGS " Setup AP Mode");
    lv_obj_set_style_text_color(lbl_ap, lv_color_white(), 0);
    lv_obj_center(lbl_ap);
    lv_obj_add_event_cb(btn_ap, btn_ap_mode_cb, LV_EVENT_CLICKED, NULL);
    by += STEP;

    lv_obj_t * btn_back_settings = lv_button_create(tile_settings);
    lv_obj_set_size(btn_back_settings, 240, BH);
    lv_obj_set_style_bg_color(btn_back_settings, lv_color_make(100, 100, 100), 0);
    lv_obj_align(btn_back_settings, LV_ALIGN_TOP_MID, 0, by);

    lv_obj_t * lbl_back_settings = lv_label_create(btn_back_settings);
    lv_label_set_text(lbl_back_settings, LV_SYMBOL_LEFT " Back");
    lv_obj_set_style_text_color(lbl_back_settings, lv_color_white(), 0);
    lv_obj_center(lbl_back_settings);
    lv_obj_add_event_cb(btn_back_settings, btn_back_settings_cb, LV_EVENT_CLICKED, NULL);
    by += STEP;

    // Flash: restarts the watch straight into the ROM bootloader (download mode), so it can be flashed from the
    // computer without the PWR 5 s / BOOT dance. Last button on the screen on purpose.
    lv_obj_t * btn_flash = lv_button_create(tile_settings);
    lv_obj_set_size(btn_flash, 240, BH);
    lv_obj_set_style_bg_color(btn_flash, lv_color_make(150, 85, 0), 0);
    lv_obj_align(btn_flash, LV_ALIGN_TOP_MID, 0, by);

    lv_obj_t * lbl_flash = lv_label_create(btn_flash);
    lv_label_set_text(lbl_flash, LV_SYMBOL_DOWNLOAD " Flash");
    lv_obj_set_style_text_color(lbl_flash, lv_color_white(), 0);
    lv_obj_center(lbl_flash);
    lv_obj_add_event_cb(btn_flash, btn_flash_cb, LV_EVENT_CLICKED, NULL);
    by += STEP;

    // Shut down: powers the watch off through the PMU (no need to hold the power key). Two taps, see btn_shutdown_cb.
    lv_obj_t * btn_shutdown = lv_button_create(tile_settings);
    lv_obj_set_size(btn_shutdown, 240, BH);
    lv_obj_set_style_bg_color(btn_shutdown, lv_color_make(170, 30, 30), 0);
    lv_obj_align(btn_shutdown, LV_ALIGN_TOP_MID, 0, by);

    lbl_shutdown = lv_label_create(btn_shutdown);
    lv_label_set_text(lbl_shutdown, LV_SYMBOL_POWER " Shut down");
    lv_obj_set_style_text_color(lbl_shutdown, lv_color_white(), 0);
    lv_obj_center(lbl_shutdown);
    lv_obj_add_event_cb(btn_shutdown, btn_shutdown_cb, LV_EVENT_CLICKED, NULL);

    // --- CAMERA TILE ---
    canvas = lv_canvas_create(tile_camera);
    if (canvas_buffer == NULL) {
        canvas_buffer = heap_caps_malloc(CAM_DISP_WIDTH * CAM_DISP_HEIGHT * 2, MALLOC_CAP_SPIRAM);
    }
    if (canvas_buffer) {
        memset(canvas_buffer, 0, CAM_DISP_WIDTH * CAM_DISP_HEIGHT * 2);
    }
    lv_canvas_set_buffer(canvas, canvas_buffer, CAM_DISP_WIDTH, CAM_DISP_HEIGHT, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(canvas, 0, 0);
    lv_obj_remove_flag(canvas, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    lbl_cam_status = lv_label_create(tile_camera);
    lv_obj_set_style_text_color(lbl_cam_status, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_cam_status, &lv_font_montserrat_20, 0);
    lv_label_set_text(lbl_cam_status, "Searching for Cam...");
    lv_obj_remove_flag(lbl_cam_status, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_align(lbl_cam_status, LV_ALIGN_CENTER, 0, 0);

    rec_dot = lv_obj_create(tile_camera);
    lv_obj_remove_style_all(rec_dot);
    lv_obj_set_size(rec_dot, 18, 18);
    lv_obj_set_style_radius(rec_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(rec_dot, lv_color_make(255, 25, 25), 0);
    lv_obj_set_style_bg_opa(rec_dot, LV_OPA_COVER, 0);
    lv_obj_remove_flag(rec_dot, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(rec_dot, LV_ALIGN_TOP_RIGHT, -30, 22);
    lv_obj_add_flag(rec_dot, LV_OBJ_FLAG_HIDDEN);

    // --- TOOLS (FILE EXPLORER) TILE ---
    lv_obj_t * btn_back_tools = lv_button_create(tile_tools);
    lv_obj_set_size(btn_back_tools, 120, 45);
    lv_obj_align(btn_back_tools, LV_ALIGN_BOTTOM_MID, 0, -5);
    lv_obj_t * lbl_back_tools = lv_label_create(btn_back_tools);
    lv_label_set_text(lbl_back_tools, LV_SYMBOL_LEFT " Close");
    lv_obj_center(lbl_back_tools);
    lv_obj_add_event_cb(btn_back_tools, btn_back_tools_cb, LV_EVENT_CLICKED, NULL);

    create_battery_indicator();

    lv_obj_set_tile(tv, tile_launcher, LV_ANIM_OFF);
    lv_timer_create(hardware_poll_timer_cb, 50, NULL);
    xTaskCreate(watchface_boot_task, "wf_boot", 8192, NULL, 2, NULL);
}


// ---------------------------------------------------------------------------------------------------------------------
// Remote control from the phone app (phone_link.c): open an app, go back / home, read which screen is showing,
// screen-off timeout. Everything takes the LVGL lock itself (recursive), so it may be called from the control task.
// ---------------------------------------------------------------------------------------------------------------------
static char s_app_name[12] = "";

void ui_app_name_set(const char * name) {
    snprintf(s_app_name, sizeof(s_app_name), "%s", name ? name : "");
}

const char * ui_current_app(void) {
    static const char * cache = "home";
    if (apps_active()) {
        cache = s_app_name[0] ? s_app_name : "app";
        return cache;
    }
    if (!tv) return cache;
    if (bsp_display_lock(150)) {
        lv_obj_t * act = lv_tileview_get_tile_active(tv);
        if (ap_overlay)                cache = "ap";
        else if (act == tile_clock)    cache = "clock";
        else if (act == tile_settings) cache = "settings";
        else if (act == tile_camera)   cache = "camera";
        else if (act == tile_tools)    cache = "files";
        else                           cache = "home";
        bsp_display_unlock();
    }
    return cache;
}

bool ui_remote_open(const char * name) {
    if (!name || !name[0] || !tv) return false;
    if (!bsp_display_lock(2000)) return false;

    ui_brightness_screen_hide();
    apps_back();                                   // an overlay app is open: close it first
    if (ap_overlay) { lv_obj_delete(ap_overlay); ap_overlay = NULL; }
    trigger_return_home();                         // leaves camera / files, back on the launcher tile

    bool ok = true;
    bool is_app = false;
    if (!strcmp(name, "home")) {
        /* already there */
    } else if (!strcmp(name, "clock"))    action_open_clock(NULL);
    else if (!strcmp(name, "settings"))   action_open_settings(NULL);
    else if (!strcmp(name, "camera"))     action_camera(NULL);
    else if (!strcmp(name, "files"))      action_tools(NULL);
    else if (!strcmp(name, "recorder"))   { apps_open_recorder(NULL); is_app = true; }
    else if (!strcmp(name, "hand"))       { apps_open_hand(NULL);     is_app = true; }
    else if (!strcmp(name, "car"))        { apps_open_car(NULL);      is_app = true; }
    else if (!strcmp(name, "servo"))      { apps_open_servo(NULL);    is_app = true; }
    else if (!strcmp(name, "notify"))     { apps_open_notify(NULL);   is_app = true; }
    else if (!strcmp(name, "dog"))        { apps_open_dog(NULL);      is_app = true; }
    else if (!strcmp(name, "alarm"))      { apps_open_alarm(NULL);     is_app = true; }
    else if (!strcmp(name, "stopwatch"))  { apps_open_stopwatch(NULL); is_app = true; }
    else if (!strcmp(name, "battery"))    { apps_open_battery(NULL);   is_app = true; }
    else ok = false;

    if (is_app) {
        if (apps_active()) ui_app_name_set(name);
        else ok = false;
    }
    bsp_display_unlock();
    phone_link_status_changed();
    return ok;
}

void ui_remote_back(void) {
    ui_navigate_back();
    phone_link_status_changed();
}

int ui_screen_timeout_get(void) { return SCREEN_TIMEOUTS_S[s_timeout_idx]; }

bool ui_screen_timeout_set(int seconds) {
    for (uint8_t i = 0; i < N_SCREEN_TIMEOUTS; i++) {
        if (SCREEN_TIMEOUTS_S[i] == seconds) {
            s_timeout_idx = i;
            save_screen_timeout();
            if (bsp_display_lock(500)) { timeout_label_refresh(); bsp_display_unlock(); }
            return true;
        }
    }
    return false;
}

void ui_settings_refresh(void) {
    if (!bsp_display_lock(500)) return;
    if (btn_wifi_toggle && lbl_wifi_toggle) update_wifi_toggle_button_ui();
    if (btn_psave && lbl_psave) update_psave_button_ui();
    update_beepscr_button_ui();
    timeout_label_refresh();
    bsp_display_unlock();
}
