// File: Smartwatch_OS/main/video_player.c
//
// MJPEG + raw RGB565 video player, see video_player.h.
//
//   LVGL task : builds the screen, handles taps, owns the lv objects
//   vid_task  : reads frames from the SD card, decodes them with the ROM tjpgd into one of two
//               RGB565 buffers, then swaps the image source under the display lock (no tearing)
//
// Two file types:
//   .mjpeg/.mjpg/.mjp : JPEG frames glued together (vid_task decodes them with the ROM tjpgd)
//   .bin/.rgb565      : raw RGB565 frames glued together, no header (raw_task, no decoder at all: the
//                       frame is read from the card straight into the display buffer, bytes swapped, shown)
//
// MJPEG file format: JPEG frames glued together. A frame ends with FF D9; that byte pair cannot occur inside
// entropy-coded data (FF is always stuffed with 00 there), and the header segments are skipped by length,
// so the frame splitter below cannot be fooled by a thumbnail or comment that contains FF D9.
#include "video_player.h"
#include "ui_app.h"
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "task_util.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/tjpgd.h"
#include "jpeg_px.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <fcntl.h>
#include <unistd.h>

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
#define RAW_DEF_W      410               // raw .bin files carry no header: size / fps come from the file name
#define RAW_DEF_H      502               //   (matrix_410x502_12fps.bin), these are used when the name has none
#define RAW_MAX_FAILS  3                 // this many failed frame reads in a row -> "SD read error"
#ifndef RAW_BOUNCE
#define RAW_BOUNCE     (16 * 1024)       // raw reads go through this internal DMA buffer (SD driver DMAs straight into it)
#endif
#ifndef RAW_BIG_ENDIAN
#define RAW_BIG_ENDIAN 1                 // the exporter writes each pixel high byte first; set 0 for little-endian files
#endif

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

// ---------------------------------------------------------------- file type
static bool ext_is(const char *path, const char *ext) {
    const char *slash = strrchr(path, '/');
    const char *dot = strrchr(path, '.');
    if (!dot || (slash && dot < slash)) return false;
    return strcasecmp(dot, ext) == 0;
}

static bool is_raw_path(const char *path) {
    return ext_is(path, ".bin") || ext_is(path, ".rgb565");
}

bool video_player_supports(const char *path) {
    if (!path) return false;
    return ext_is(path, ".mjpeg") || ext_is(path, ".mjpg") || ext_is(path, ".mjp") || is_raw_path(path);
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

// ---------------------------------------------------------------- playback statistics
// One INFO line every ~2 s on the serial console: what fps you really get and where the time goes.
//   a = reading the frame from the card (plus splitting it, for MJPEG)   b = decoding / converting
//   c = waiting for LVGL to take the frame (the display lock)
typedef struct {
    int64_t t0, a_us, b_us, c_us;
    int shown, skipped;
} vstat_t;

static void vstat_log(vstat_t *st, const char *what, int target_fps) {
    int64_t now = esp_timer_get_time();
    if (st->t0 == 0) { st->t0 = now; return; }
    if (now - st->t0 < 2000000) return;
    int n = st->shown ? st->shown : 1;
    ESP_LOGI(TAG, "%s: %.1f fps shown (target %d), %d skipped | per frame: read %d ms, %s %d ms, display wait %d ms",
             what, st->shown * 1e6 / (double)(now - st->t0), target_fps, st->skipped,
             (int)(st->a_us / n / 1000), strcmp(what, "mjpeg") == 0 ? "decode" : "convert",
             (int)(st->b_us / n / 1000), (int)(st->c_us / n / 1000));
    memset(st, 0, sizeof(*st));
    st->t0 = now;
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
    vstat_t st = {0};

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
            memset(&st, 0, sizeof(st));
            continue;
        }

        size_t flen = 0;
        int hint = 0;
        int64_t ts0 = esp_timer_get_time();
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

        int64_t ts1 = esp_timer_get_time();
        dctx_t c = { .out = s_buf[back], .up = up, .dw = dw, .dh = dh, .ow = dw * up };
        bool ok = jpeg_decode(fr, flen, pool, &c, scale, fw, fh);
        int64_t ts2 = esp_timer_get_time();
        rd_consume(&r, flen);
        s_permille = fsize ? (int)(((r.base + r.pos) * 1000ULL) / fsize) : 0;
        if (s_permille > 1000) s_permille = 1000;
        if (!ok) {
            if (++bad_run >= MAX_BAD_FRAMES) { ui_msg(gen, "Video frames cannot be decoded", true); goto out; }
            continue;
        }
        bad_run = 0;
        if (ui_show(gen, back, shown == 0)) { back ^= 1; shown++; st.shown++; }
        else if (!s_root || gen != s_gen) break;
        st.a_us += ts1 - ts0; st.b_us += ts2 - ts1; st.c_us += esp_timer_get_time() - ts2;
        vstat_log(&st, "mjpeg", fps);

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
                    st.skipped++;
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

// ---------------------------------------------------------------- raw RGB565 playback (.bin / .rgb565)
//
// A raw file is frame after frame of width*height*2 bytes, nothing else. Width, height and fps come from
// the file name ("matrix_410x502_12fps.bin" is what the exporter page writes); without them 410x502 at
// 12 fps is assumed. There is no decoder: every frame is one read from the card into the display buffer,
// a byte swap (the file is high byte first, LVGL wants native little-endian words), then shown.
// Frames are skipped with lseek, so a card that is too slow for the frame rate costs nothing extra.

// "name_410x502_12fps.bin" -> w=410 h=502 fps=12. A part that is missing leaves the value as it was.
static void raw_parse_name(const char *path, int *w, int *h, int *fps) {
    const char *base = strrchr(path, '/');
    base = base ? base + 1 : path;
    for (const char *p = base; *p; p++) {
        if (!isdigit((unsigned char)*p)) continue;
        char *e = NULL;
        long a = strtol(p, &e, 10);
        if ((*e == 'x' || *e == 'X') && isdigit((unsigned char)e[1])) {
            char *e2 = NULL;
            long b = strtol(e + 1, &e2, 10);
            if (a >= 1 && a <= 4096 && b >= 1 && b <= 4096) { *w = (int)a; *h = (int)b; }
            e = e2;
        } else if (strncasecmp(e, "fps", 3) == 0) {
            if (a >= 1 && a <= MAX_FPS) *fps = (int)a;
        }
        p = e - 1;                                    // the loop increment moves on to the first char after the number
    }
}

// ---- raw convert begin (also compiled by a PC test) ----------------------------------------------------
// A frame arrives in pieces (RAW_BOUNCE bytes, from an internal DMA buffer) and every piece is converted straight
// into the display buffer: one pass over the data instead of "read into PSRAM, then swap / double in a second pass".

// Big-endian file words -> native words. n32 = number of 32-bit words (2 pixels each), both buffers 4-byte aligned.
static inline void raw_copy_swap32(uint32_t *dst, const uint32_t *src, size_t n32) {
#if RAW_BIG_ENDIAN
    for (size_t i = 0; i < n32; i++) {
        uint32_t v = src[i];
        dst[i] = ((v & 0x00FF00FFu) << 8) | ((v >> 8) & 0x00FF00FFu);
    }
#else
    memcpy(dst, src, n32 * 4);
#endif
}

static inline uint16_t raw_px(uint16_t v) {
#if RAW_BIG_ENDIAN
    return __builtin_bswap16(v);
#else
    return v;
#endif
}

// Pixel doubling state: the next source pixel goes to column x of the current pair of output rows.
typedef struct { uint32_t *r0, *r1; int x, w; } raw_dbl_t;

static void raw_dbl_init(raw_dbl_t *d, uint16_t *dst, int w) {
    d->r0 = (uint32_t *)dst;                          // output rows are 2*w pixels = w words wide
    d->r1 = d->r0 + w;
    d->x = 0;
    d->w = w;
}

// npx source pixels (as stored in the file) -> 2x2 blocks of native pixels.
static void raw_dbl_chunk(raw_dbl_t *d, const uint16_t *src, size_t npx) {
    uint32_t *r0 = d->r0, *r1 = d->r1;
    int x = d->x;
    const int w = d->w;
    for (size_t i = 0; i < npx; i++) {
        uint32_t px = raw_px(src[i]);
        uint32_t v = px | (px << 16);
        r0[x] = v;
        r1[x] = v;
        if (++x == w) { x = 0; r0 += 2 * w; r1 += 2 * w; }
    }
    d->r0 = r0; d->r1 = r1; d->x = x;
}

// Converts one piece of `keep` bytes (multiple of 4 unless it is the last piece of the frame) that sits at byte
// offset `off` of the frame.
static void raw_convert_piece(const uint8_t *bnc, size_t keep, size_t off, uint16_t *dst, raw_dbl_t *dbl, int up) {
    if (up == 2) {
        raw_dbl_chunk(dbl, (const uint16_t *)bnc, keep / 2);
        return;
    }
    size_t words = keep >> 2;
    raw_copy_swap32((uint32_t *)((uint8_t *)dst + off), (const uint32_t *)bnc, words);
    if (keep & 2) {                                   // odd number of pixels in the frame: one 16-bit pixel is left
        size_t i = off / 2 + words * 2;
        dst[i] = raw_px(((const uint16_t *)bnc)[words * 2]);
    }
}
// ---- raw convert end ------------------------------------------------------------------------------------

// Reads one frame of fbytes from fd and converts it into dst (w*up by h*up pixels, native). false = card error,
// short file, or the player is closing. *rd_us accumulates the time spent inside read().
static bool raw_read_frame(int fd, uint8_t *bnc, size_t bsz, size_t fbytes, uint16_t *dst, int w, int up, int64_t *rd_us) {
    raw_dbl_t dbl = {0};
    if (up == 2) raw_dbl_init(&dbl, dst, w);
    size_t got = 0;
    while (got < fbytes && !s_stop) {
        size_t want = fbytes - got;
        if (want > bsz) want = bsz;
        int64_t t0 = esp_timer_get_time();
        size_t have = 0;
        while (have < want) {                         // read() may return less than asked: keep going like fread does
            int n = read(fd, bnc + have, want - have);
            if (n <= 0) break;
            have += (size_t)n;
        }
        *rd_us += esp_timer_get_time() - t0;
        if (have < want) return false;                // card error or truncated file
        size_t keep = want;
        raw_convert_piece(bnc, keep, got, dst, &dbl, up);
        got += keep;
    }
    return got == fbytes;
}

static void raw_task(void *arg) {
    job_t *job = (job_t *)arg;
    const uint32_t gen = job->gen;
    int w = RAW_DEF_W, h = RAW_DEF_H, fps = DEF_FPS;
    raw_parse_name(job->path, &w, &h, &fps);
    int fd = open(job->path, O_RDONLY);
    ESP_LOGI(TAG, "play raw %s (%s)", job->path, fd >= 0 ? "opened" : "cannot open");
    free(job->path);
    free(job);

    uint8_t *bnc = NULL;                              // bounce buffer: internal DMA RAM if possible
    size_t bsz = 0;
    off_t sz = 0;
    uint64_t fsize = 0, fbytes = 0;
    uint32_t nframes = 0, idx = 0;
    int up = 1, ow = 0, oh = 0, back = 0, shown = 0, fails = 0;
    int64_t period = 1000000 / fps, t_next = 0;
    vstat_t st = {0};

    if (fd < 0) { ui_msg(gen, "Cannot open the file", true); goto out; }
    if (w > SCR_W || h > SCR_H) { ui_msg(gen, "Frame size in the file name is bigger than the screen", true); goto out; }

    sz = lseek(fd, 0, SEEK_END);
    lseek(fd, 0, SEEK_SET);
    fsize = sz < 0 ? 0x7FFFFFFFULL : (uint64_t)sz;    // lseek here is 32 bit: play at most the first 2 GB
    if (fsize > 0x7FFFFFFFULL) fsize = 0x7FFFFFFFULL;
    fbytes = (uint64_t)w * h * 2;
    nframes = (uint32_t)(fsize / fbytes);
    if (nframes == 0) { ui_msg(gen, "File is smaller than one frame. Name it like matrix_410x502_12fps.bin", true); goto out; }
    if (fsize % fbytes) ESP_LOGW(TAG, "file size is not a multiple of the frame size (%llu B): wrong size in the name?",
                                 (unsigned long long)fbytes);

    up = (w * 2 <= SCR_W + 2 && h * 2 <= SCR_H + 2) ? 2 : 1;
    ow = w * up; oh = h * up;
    for (int i = 0; i < 2; i++) {
        s_buf[i] = (uint16_t *)heap_caps_aligned_alloc(64, (size_t)ow * oh * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_buf[i]) { ui_msg(gen, "Out of memory", true); goto out; }
        memset(s_buf[i], 0, (size_t)ow * oh * 2);
        make_dsc(i, ow, oh);
    }
    bsz = RAW_BOUNCE;
    bnc = (uint8_t *)heap_caps_aligned_alloc(16, bsz, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if (!bnc) {                                       // internal RAM is tight: slower (PSRAM) but it still works
        bsz = 32 * 1024;
        bnc = (uint8_t *)heap_caps_aligned_alloc(64, bsz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        ESP_LOGW(TAG, "no internal DMA RAM for the read buffer, using PSRAM (slower)");
    }
    if (!bnc) { ui_msg(gen, "Out of memory", true); goto out; }
    period = 1000000 / fps;
    ESP_LOGI(TAG, "raw video %dx%d, x%d, %d fps, %u frames, file %llu B, read piece %u B",
             w, h, up, fps, (unsigned)nframes, (unsigned long long)fsize, (unsigned)bsz);
    t_next = esp_timer_get_time();

    while (!s_stop) {
        if (s_restart) { s_restart = false; idx = 0; lseek(fd, 0, SEEK_SET); t_next = esp_timer_get_time(); }
        if (s_paused) {
            vTaskDelay(pdMS_TO_TICKS(40));
            t_next = esp_timer_get_time();
            memset(&st, 0, sizeof(st));
            continue;
        }
        if (idx >= nframes) {                         // end of the video
            if (s_loop) { idx = 0; lseek(fd, 0, SEEK_SET); continue; }
            s_permille = 1000;
            s_ended = true;
            s_paused = true;
            continue;
        }

        // one frame from the card, in pieces so that closing the player never waits for a whole frame
        int64_t rd_us = 0, tf0 = esp_timer_get_time();
        bool got = raw_read_frame(fd, bnc, bsz, (size_t)fbytes, s_buf[back], w, up, &rd_us);
        int64_t tf1 = esp_timer_get_time();
        if (s_stop) break;
        if (!got) {                                   // card error or truncated file
            if (++fails >= RAW_MAX_FAILS) { ui_msg(gen, "SD card read error", true); goto out; }
            idx = nframes;                            // the next pass loops / ends and seeks back to a clean position
            continue;
        }
        fails = 0;
        idx++;
        s_permille = (int)(((uint64_t)idx * 1000ULL) / nframes);

        if (ui_show(gen, back, shown == 0)) { back ^= 1; shown++; st.shown++; }
        else if (!s_root || gen != s_gen) break;
        st.a_us += rd_us; st.b_us += (tf1 - tf0) - rd_us; st.c_us += esp_timer_get_time() - tf1;
        vstat_log(&st, "raw", fps);

        // pacing: wait for the next frame time; when behind, skip frames by seeking over them
        t_next += period;
        int64_t now = esp_timer_get_time();
        if (now < t_next) {
            int ms = (int)((t_next - now) / 1000);
            if (ms > 0) vTaskDelay(pdMS_TO_TICKS(ms));
            else taskYIELD();
        } else {
            int64_t lag = now - t_next;
            if (lag > 600000) {
                t_next = now;                         // far behind (card stall): restart the clock instead of racing
            } else {
                uint32_t skip = (uint32_t)(lag / period);
                if (skip > 0) {
                    if (skip > nframes - idx) skip = nframes - idx;
                    idx += skip;
                    st.skipped += (int)skip;
                    t_next += (int64_t)skip * period;
                    lseek(fd, (off_t)((uint64_t)idx * fbytes), SEEK_SET);
                }
            }
            vTaskDelay(1);                            // let idle / LVGL run
        }
    }

out:
    if (fd >= 0) close(fd);
    if (bnc) heap_caps_free(bnc);
    ESP_LOGI(TAG, "raw stopped after %d frames", shown);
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
    if (!job || !dup || task_create_retry(is_raw_path(path) ? raw_task : vid_task, "vid_play", 6144, job, 4, NULL, 8) != pdPASS) {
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
