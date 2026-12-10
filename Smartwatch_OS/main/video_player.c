// File: Smartwatch_OS/main/video_player.c
//
// MJPEG video player, see video_player.h.
//
//   LVGL task : builds the screen, handles taps, owns the lv objects
//   vid_task  : reads frames from the SD card, decodes them with the ROM tjpgd into one of two
//               RGB565 buffers, then swaps the image source under the display lock (no tearing)
//
// File format: JPEG frames glued together. A frame ends with FF D9; that byte pair cannot occur inside
// entropy-coded data (FF is always stuffed with 00 there), and the header segments are skipped by length,
// so the frame splitter below cannot be fooled by a thumbnail or comment that contains FF D9.
#include "video_player.h"
#include "ui_app.h"
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/tjpgd.h"
#include "jpeg_px.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "VIDEO";

#define SCR_W          410
#define SCR_H          502
#ifndef RD_CAP
#define RD_CAP         (192 * 1024)      // read buffer: one frame must fit (bigger frames are skipped)
#endif
#ifndef RD_CHUNK
#define RD_CHUNK       (32 * 1024)       // SD read size (small so a refill never stalls for long)
#endif
#define POOL_SZ        12288             // tjpgd work area
#define DEF_FPS        12
#define MAX_FPS        30
#define CTRL_HIDE_MS   3500
#define MAX_BAD_FRAMES 40                // this many undecodable frames in a row -> give up

// ---------------------------------------------------------------- state shared with the task
static lv_obj_t *s_root, *s_img, *s_msg, *s_ctrl, *s_play_lbl, *s_loop_btn, *s_bar;
static lv_timer_t *s_timer;
static lv_obj_t *s_tv;
static lv_image_dsc_t s_dsc[2];
static uint16_t *s_buf[2];

static volatile bool s_stop, s_paused, s_ended, s_restart, s_task_running;
static volatile bool s_loop = true;
static volatile int  s_permille;
static volatile uint32_t s_gen;
static int s_refs;                       // task + UI both hold the frame buffers; the last one frees them
static uint32_t s_ctrl_ms;

bool video_player_is_open(void)    { return s_root != NULL; }
bool video_player_is_playing(void) { return s_root != NULL && s_task_running && !s_paused && !s_ended; }

void video_player_boot_click(void) {
    if (!s_root) return;
    if (s_ended)       { s_restart = true; s_ended = false; s_paused = false; }
    else               s_paused = !s_paused;
}

// ---------------------------------------------------------------- frame reader
typedef struct {
    FILE    *f;
    uint8_t *buf;
    size_t   cap, len, pos;
    uint64_t base;                       // file offset of buf[0]
    bool     eof;
} rd_t;

// Make sure `need` bytes are available at buf+pos (compacting / reading when necessary).
static bool rd_need(rd_t *r, size_t need) {
    if (r->len - r->pos >= need) return true;
    if (need > r->cap) return false;
    if (r->pos > 0) {
        memmove(r->buf, r->buf + r->pos, r->len - r->pos);
        r->len -= r->pos;
        r->base += r->pos;
        r->pos = 0;
    }
    while (r->len < need && !r->eof) {
        size_t room = r->cap - r->len;
        if (room > RD_CHUNK) room = RD_CHUNK;
        size_t n = fread(r->buf + r->len, 1, room, r->f);
        if (n == 0) r->eof = true; else r->len += n;
    }
    return r->len >= need;
}

static void rd_rewind(rd_t *r) {
    fseek(r->f, 0, SEEK_SET);
    r->len = r->pos = 0;
    r->base = 0;
    r->eof = false;
}

// Finds the next complete JPEG. Returns 1 with the frame at r->buf + r->pos (length *flen), 0 at the end of the file.
// A frame is only consumed by rd_consume(). *fps is set when the frame carries an "fps=NN" comment.
static int rd_frame(rd_t *r, size_t *flen, int *fps) {
    for (;;) {
        // 1) find FF D8
        for (;;) {
            if (!rd_need(r, 2)) return 0;
            const uint8_t *p = r->buf + r->pos;
            size_t avail = r->len - r->pos, i = 0;
            while (i + 1 < avail && !(p[i] == 0xFF && p[i + 1] == 0xD8)) i++;
            r->pos += i;
            if (i + 1 < avail) break;                    // SOI is at pos
        }
        // 2) walk the segments to the matching FF D9
        size_t o = 2;
        bool bad = false, done = false;
        while (!bad && !done) {
            if (o + 8 > r->cap || !rd_need(r, o + 2)) { bad = (o + 8 > r->cap); if (!bad) return 0; break; }
            const uint8_t *p = r->buf + r->pos;
            if (p[o] != 0xFF) { bad = true; break; }
            uint8_t m = p[o + 1];
            if (m == 0xFF) { o++; continue; }
            if (m == 0xD9) { o += 2; done = true; break; }
            if (m == 0x00 || m == 0x01 || (m >= 0xD0 && m <= 0xD8)) { o += 2; continue; }
            if (!rd_need(r, o + 4)) return 0;
            p = r->buf + r->pos;
            size_t seg = ((size_t)p[o + 2] << 8) | p[o + 3];
            if (seg < 2) { bad = true; break; }
            if (m == 0xFE && seg <= 200 && fps && rd_need(r, o + 2 + seg)) {    // comment: "EWVID fps=10 ..."
                char t[72];
                size_t n = seg - 2 < sizeof(t) - 1 ? seg - 2 : sizeof(t) - 1;
                memcpy(t, r->buf + r->pos + o + 4, n);
                t[n] = 0;
                const char *q = strstr(t, "fps=");
                if (q) { int v = atoi(q + 4); if (v >= 1 && v <= MAX_FPS) *fps = v; }
            }
            o += 2 + seg;
            if (m == 0xDA) {                              // entropy-coded data: look for the next real marker
                for (;;) {
                    if (o + 8 > r->cap) { bad = true; break; }
                    if (!rd_need(r, o + 2)) return 0;
                    p = r->buf + r->pos;
                    size_t avail = r->len - r->pos;
                    while (o + 1 < avail && !(p[o] == 0xFF && p[o + 1] != 0x00 && p[o + 1] != 0xFF &&
                                              !(p[o + 1] >= 0xD0 && p[o + 1] <= 0xD7))) o++;
                    if (o + 1 < avail) break;             // p[o], p[o+1] = a real marker (usually FF D9)
                }
            }
        }
        if (bad) { r->pos += 2; continue; }               // skip this SOI, try the next one
        *flen = o;
        return 1;
    }
}

static inline void rd_consume(rd_t *r, size_t n) { r->pos += n; }

// ---------------------------------------------------------------- JPEG decoding
typedef struct {
    const uint8_t *p;
    size_t len, pos;
    uint16_t *out;
    int up;                  // 1 or 2 (pixel doubling)
    int dw, dh;              // decoded size
    int ow;                  // output width in pixels
} dctx_t;

static unsigned int jin(JDEC *jd, uint8_t *dst, unsigned int n) {
    dctx_t *c = (dctx_t *)jd->device;
    size_t left = c->len - c->pos;
    if (n > left) n = (unsigned int)left;
    if (dst) memcpy(dst, c->p + c->pos, n);
    c->pos += n;
    return n;
}

static unsigned int jout(JDEC *jd, void *bitmap, JRECT *rc) {
    dctx_t *c = (dctx_t *)jd->device;
    int w = rc->right - rc->left + 1;
    int h = rc->bottom - rc->top + 1;
    int wx = w;
    if (rc->left + wx > c->dw) wx = c->dw - rc->left;
    if (wx <= 0) return 1;
    for (int y = 0; y < h; y++) {
        int sy = rc->top + y;
        if (sy >= c->dh) break;
        if (c->up == 1) {
            uint16_t *d = c->out + (size_t)sy * c->ow + rc->left;
            for (int x = 0; x < wx; x++) d[x] = jpx_get(bitmap, y * w + x);
        } else {
            uint32_t *d0 = (uint32_t *)(c->out + (size_t)(sy * 2) * c->ow + rc->left * 2);
            uint32_t *d1 = d0 + c->ow / 2;
            for (int x = 0; x < wx; x++) {
                uint32_t px = jpx_get(bitmap, y * w + x);
                uint32_t v = px | (px << 16);
                d0[x] = v;
                d1[x] = v;
            }
        }
    }
    return 1;
}

// scale: tjpgd 1/(1<<scale) output size.
static bool jpeg_probe(const uint8_t *p, size_t len, uint8_t *pool, int *w, int *h) {
    dctx_t c = { .p = p, .len = len };
    JDEC jd;
    if (jd_prepare(&jd, jin, pool, POOL_SZ, &c) != JDR_OK) return false;
    *w = jd.width;
    *h = jd.height;
    return true;
}

static bool jpeg_decode(const uint8_t *p, size_t len, uint8_t *pool, dctx_t *c, int scale, int expect_w, int expect_h) {
    c->p = p; c->len = len; c->pos = 0;
    JDEC jd;
    if (jd_prepare(&jd, jin, pool, POOL_SZ, c) != JDR_OK) return false;
    if (jd.width != expect_w || jd.height != expect_h) return false;
    return jd_decomp(&jd, jout, (uint8_t)scale) == JDR_OK;
}

// ---------------------------------------------------------------- buffers
static void release_bufs(void) {
    if (__atomic_sub_fetch(&s_refs, 1, __ATOMIC_SEQ_CST) != 0) return;
    for (int i = 0; i < 2; i++) {
        if (s_buf[i]) { heap_caps_free(s_buf[i]); s_buf[i] = NULL; }
    }
}

// ---------------------------------------------------------------- UI helpers used by the task
static void ui_msg(uint32_t gen, const char *txt, bool error) {
    if (!bsp_display_lock(300)) return;
    if (s_root && gen == s_gen && s_msg) {
        if (txt) {
            lv_label_set_text(s_msg, txt);
            lv_obj_set_style_text_color(s_msg, error ? lv_palette_main(LV_PALETTE_RED) : lv_color_white(), 0);
            lv_obj_remove_flag(s_msg, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_msg, LV_OBJ_FLAG_HIDDEN);
        }
    }
    bsp_display_unlock();
}

static bool ui_show(uint32_t gen, int idx, bool first) {
    if (!bsp_display_lock(100)) return false;
    bool ok = false;
    if (s_root && gen == s_gen && s_img) {
        lv_image_set_src(s_img, &s_dsc[idx]);
        if (first) {
            lv_obj_align(s_img, LV_ALIGN_CENTER, 0, 0);
            if (s_msg) lv_obj_add_flag(s_msg, LV_OBJ_FLAG_HIDDEN);
        }
        ok = true;
    }
    bsp_display_unlock();
    return ok;
}

// ---------------------------------------------------------------- decode task
typedef struct { char *path; uint32_t gen; } job_t;

static void make_dsc(int i, int w, int h) {
    memset(&s_dsc[i], 0, sizeof(s_dsc[i]));
    s_dsc[i].header.magic = LV_IMAGE_HEADER_MAGIC;
    s_dsc[i].header.cf = LV_COLOR_FORMAT_RGB565;
    s_dsc[i].header.w = w;
    s_dsc[i].header.h = h;
    s_dsc[i].header.stride = w * 2;
    s_dsc[i].data_size = (uint32_t)w * h * 2;
    s_dsc[i].data = (const uint8_t *)s_buf[i];
}

static void vid_task(void *arg) {
    job_t *job = (job_t *)arg;
    const uint32_t gen = job->gen;
    FILE *f = fopen(job->path, "rb");
    ESP_LOGI(TAG, "play %s (%s)", job->path, f ? "opened" : "cannot open");
    free(job->path);
    free(job);

    rd_t r = { .f = f, .cap = RD_CAP };
    uint8_t *pool = NULL;
    int fps = DEF_FPS, fps_hint = 0;
    int64_t period = 1000000 / DEF_FPS, t_next = 0;
    uint64_t fsize = 0;
    bool dims_known = false;
    int fw = 0, fh = 0, dw = 0, dh = 0, scale = 0, up = 1;
    int back = 0;
    int bad_run = 0, shown = 0;
    bool got_any = false;

    if (!f) { ui_msg(gen, "Cannot open the file", true); goto out; }
    fseek(f, 0, SEEK_END);
    fsize = (uint64_t)ftell(f);
    fseek(f, 0, SEEK_SET);

    r.buf = (uint8_t *)heap_caps_malloc(RD_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    pool = (uint8_t *)heap_caps_malloc(POOL_SZ, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!pool) pool = (uint8_t *)heap_caps_malloc(POOL_SZ, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!r.buf || !pool) { ui_msg(gen, "Out of memory", true); goto out; }

    t_next = esp_timer_get_time();

    while (!s_stop) {
        if (s_restart) { s_restart = false; rd_rewind(&r); got_any = false; t_next = esp_timer_get_time(); }
        if (s_paused) {
            vTaskDelay(pdMS_TO_TICKS(40));
            t_next = esp_timer_get_time();
            continue;
        }

        size_t flen = 0;
        int hint = 0;
        if (!rd_frame(&r, &flen, dims_known ? NULL : &hint)) {          // end of the file
            if (!got_any) {
                ui_msg(gen, dims_known ? "No more frames" : "No video frames found in this file", true);
                goto out;
            }
            if (s_loop) { rd_rewind(&r); got_any = false; continue; }
            s_permille = 1000;
            s_ended = true;
            s_paused = true;
            continue;
        }
        got_any = true;
        const uint8_t *fr = r.buf + r.pos;
        if (hint) fps_hint = hint;

        if (!dims_known) {
            int w = 0, h = 0;
            if (!jpeg_probe(fr, flen, pool, &w, &h)) {
                ui_msg(gen, "Unsupported video (needs baseline JPEG frames)", true);
                goto out;
            }
            fw = w; fh = h;
            scale = 0;
            while (scale < 3 && (((w + (1 << scale) - 1) >> scale) > SCR_W || ((h + (1 << scale) - 1) >> scale) > SCR_H)) scale++;
            dw = (w + (1 << scale) - 1) >> scale;
            dh = (h + (1 << scale) - 1) >> scale;
            up = (dw * 2 <= SCR_W + 2 && dh * 2 <= SCR_H + 2) ? 2 : 1;
            int ow = dw * up, oh = dh * up;
            for (int i = 0; i < 2; i++) {
                s_buf[i] = (uint16_t *)heap_caps_aligned_alloc(64, (size_t)ow * oh * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (!s_buf[i]) { ui_msg(gen, "Out of memory", true); goto out; }
                memset(s_buf[i], 0, (size_t)ow * oh * 2);
                make_dsc(i, ow, oh);
            }
            fps = fps_hint ? fps_hint : DEF_FPS;
            period = 1000000 / fps;
            dims_known = true;
            ESP_LOGI(TAG, "video %dx%d -> decode 1/%d = %dx%d, x%d, %d fps, file %llu B", w, h, 1 << scale, dw, dh, up, fps,
                     (unsigned long long)fsize);
            t_next = esp_timer_get_time();
        }

        dctx_t c = { .out = s_buf[back], .up = up, .dw = dw, .dh = dh, .ow = dw * up };
        bool ok = jpeg_decode(fr, flen, pool, &c, scale, fw, fh);
        rd_consume(&r, flen);
        s_permille = fsize ? (int)(((r.base + r.pos) * 1000ULL) / fsize) : 0;
        if (s_permille > 1000) s_permille = 1000;
        if (!ok) {
            if (++bad_run >= MAX_BAD_FRAMES) { ui_msg(gen, "Video frames cannot be decoded", true); goto out; }
            continue;
        }
        bad_run = 0;
        if (ui_show(gen, back, shown == 0)) { back ^= 1; shown++; }
        else if (!s_root || gen != s_gen) break;

        // pacing: wait for the next frame time, or skip frames when the decoder is behind
        t_next += period;
        int64_t now = esp_timer_get_time();
        if (now < t_next) {
            int ms = (int)((t_next - now) / 1000);
            if (ms > 0) vTaskDelay(pdMS_TO_TICKS(ms));
            else taskYIELD();
        } else {
            int64_t lag = now - t_next;
            if (lag > 600000) {
                t_next = now;
            } else {
                int skip = (int)(lag / period);
                while (skip-- > 0) {
                    size_t sl = 0;
                    if (!rd_frame(&r, &sl, NULL)) break;
                    rd_consume(&r, sl);
                    t_next += period;
                }
            }
            vTaskDelay(1);                                  // let idle / LVGL run
        }
    }

out:
    if (f) fclose(f);
    if (r.buf) heap_caps_free(r.buf);
    if (pool) heap_caps_free(pool);
    ESP_LOGI(TAG, "stopped after %d frames", shown);
    release_bufs();
    s_task_running = false;
    vTaskDelete(NULL);
}

// ---------------------------------------------------------------- UI
static void show_ctrl(bool on) {
    if (!s_ctrl) return;
    if (on) { lv_obj_remove_flag(s_ctrl, LV_OBJ_FLAG_HIDDEN); s_ctrl_ms = lv_tick_get(); }
    else      lv_obj_add_flag(s_ctrl, LV_OBJ_FLAG_HIDDEN);
}

static void root_cb(lv_event_t *e) {
    (void)e;
    if (!s_root) return;
    show_ctrl(lv_obj_has_flag(s_ctrl, LV_OBJ_FLAG_HIDDEN));
}

static void close_cb(lv_event_t *e) { (void)e; video_player_close(); }

static void play_cb(lv_event_t *e) {
    (void)e;
    video_player_boot_click();
    s_ctrl_ms = lv_tick_get();
}

static void style_loop(void) {
    if (!s_loop_btn) return;
    lv_obj_set_style_bg_color(s_loop_btn, s_loop ? lv_palette_main(LV_PALETTE_BLUE) : lv_color_hex(0x303030), 0);
}

static void loop_cb(lv_event_t *e) {
    (void)e;
    s_loop = !s_loop;
    style_loop();
    s_ctrl_ms = lv_tick_get();
}

static void timer_cb(lv_timer_t *t) {
    (void)t;
    if (!s_root) return;
    if (s_bar) lv_bar_set_value(s_bar, s_permille, LV_ANIM_OFF);
    bool idle = s_paused || s_ended;
    if (s_play_lbl) lv_label_set_text(s_play_lbl, idle ? LV_SYMBOL_PLAY : LV_SYMBOL_PAUSE);
    if (idle) {
        if (lv_obj_has_flag(s_ctrl, LV_OBJ_FLAG_HIDDEN)) show_ctrl(true);
        s_ctrl_ms = lv_tick_get();
    } else if (!lv_obj_has_flag(s_ctrl, LV_OBJ_FLAG_HIDDEN) && lv_tick_elaps(s_ctrl_ms) > CTRL_HIDE_MS) {
        show_ctrl(false);
    }
}

static void delete_cb(lv_event_t *e) {
    (void)e;
    release_bufs();
}

static lv_obj_t *round_btn(lv_obj_t *parent, int size, const char *sym, const lv_font_t *font, lv_event_cb_t cb) {
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, size, size);
    lv_obj_set_style_bg_color(b, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_70, 0);
    lv_obj_set_style_radius(b, LV_RADIUS_CIRCLE, 0);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, sym);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_center(l);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    return b;
}

void video_player_open(lv_obj_t *parent, const char *path) {
    if (s_root) return;
    if (s_task_running) { ESP_LOGW(TAG, "previous playback still stopping, ignoring"); return; }

    s_stop = false; s_paused = false; s_ended = false; s_restart = false;
    s_permille = 0;
    s_gen++;
    s_buf[0] = s_buf[1] = NULL;
    s_refs = 2;

    s_root = lv_obj_create(parent);
    lv_obj_remove_style_all(s_root);
    lv_obj_set_size(s_root, SCR_W, SCR_H);
    lv_obj_set_pos(s_root, 0, 0);
    lv_obj_set_style_bg_color(s_root, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_root, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_root, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_root, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_move_foreground(s_root);
    lv_obj_add_event_cb(s_root, root_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(s_root, delete_cb, LV_EVENT_DELETE, NULL);

    s_img = lv_image_create(s_root);
    lv_obj_remove_flag(s_img, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_align(s_img, LV_ALIGN_CENTER, 0, 0);

    s_msg = lv_label_create(s_root);
    lv_obj_set_width(s_msg, SCR_W - 60);
    lv_label_set_long_mode(s_msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(s_msg, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_msg, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_msg, lv_color_white(), 0);
    lv_label_set_text(s_msg, "Loading...");
    lv_obj_align(s_msg, LV_ALIGN_CENTER, 0, 0);

    // controls (shown first, hide themselves while playing)
    s_ctrl = lv_obj_create(s_root);
    lv_obj_remove_style_all(s_ctrl);
    lv_obj_set_size(s_ctrl, SCR_W, SCR_H);
    lv_obj_set_pos(s_ctrl, 0, 0);
    lv_obj_remove_flag(s_ctrl, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *cb = round_btn(s_ctrl, 52, LV_SYMBOL_CLOSE, &lv_font_montserrat_20, close_cb);
    lv_obj_align(cb, LV_ALIGN_TOP_RIGHT, -14, 14);

    lv_obj_t *pb = round_btn(s_ctrl, 88, LV_SYMBOL_PAUSE, &lv_font_montserrat_32, play_cb);
    lv_obj_align(pb, LV_ALIGN_CENTER, 0, 0);
    s_play_lbl = lv_obj_get_child(pb, 0);

    s_loop_btn = round_btn(s_ctrl, 52, LV_SYMBOL_LOOP, &lv_font_montserrat_20, loop_cb);
    lv_obj_align(s_loop_btn, LV_ALIGN_BOTTOM_LEFT, 14, -34);
    style_loop();

    s_bar = lv_bar_create(s_ctrl);
    lv_obj_set_size(s_bar, SCR_W - 28, 6);
    lv_obj_align(s_bar, LV_ALIGN_BOTTOM_MID, 0, -14);
    lv_bar_set_range(s_bar, 0, 1000);
    lv_bar_set_value(s_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_bar, lv_color_hex(0x404040), 0);
    lv_obj_set_style_bg_color(s_bar, lv_palette_main(LV_PALETTE_BLUE), LV_PART_INDICATOR);
    s_ctrl_ms = lv_tick_get();

    s_timer = lv_timer_create(timer_cb, 200, NULL);

    s_tv = tile_tools ? lv_obj_get_parent(tile_tools) : NULL;
    if (s_tv) lv_obj_remove_flag(s_tv, LV_OBJ_FLAG_SCROLLABLE);          // swipes must not change the page

    job_t *job = (job_t *)malloc(sizeof(*job));
    char *dup = strdup(path);
    if (job) { job->path = dup; job->gen = s_gen; }      // the task reads these as soon as it starts
    s_task_running = true;
    if (!job || !dup || xTaskCreate(vid_task, "vid_play", 6144, job, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "cannot start the playback task");
        free(job); free(dup);
        s_task_running = false;
        if (s_msg) { lv_label_set_text(s_msg, "Out of memory"); lv_obj_set_style_text_color(s_msg, lv_palette_main(LV_PALETTE_RED), 0); }
        __atomic_sub_fetch(&s_refs, 1, __ATOMIC_SEQ_CST);                 // the task will never release its share
        return;
    }
}

void video_player_close(void) {
    if (!s_root) return;
    s_stop = true;
    s_gen++;
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    if (s_tv) lv_obj_add_flag(s_tv, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *root = s_root;
    s_root = s_img = s_msg = s_ctrl = s_play_lbl = s_loop_btn = s_bar = NULL;
    lv_obj_delete_async(root);
}
