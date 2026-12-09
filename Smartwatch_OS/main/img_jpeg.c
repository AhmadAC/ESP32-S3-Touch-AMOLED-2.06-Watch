// File: Smartwatch_OS/main/img_jpeg.c
#include "img_core.h"
#include <stdlib.h>
#include <string.h>
#include "rom/tjpgd.h"
#include "jpeg_px.h"
#include "sdkconfig.h"

#if defined(CONFIG_LV_USE_TJPGD) && CONFIG_LV_USE_TJPGD
#error "Disable LVGL TJPGD (CONFIG_LV_USE_TJPGD=n, delete sdkconfig and rebuild): it clashes with the ROM tjpgd used here"
#endif
#include "verbose_log.h"

static const char *TAG = "IMG_JPEG";

#ifndef IMG_JPEG_SWAP_BYTES
#define IMG_JPEG_SWAP_BYTES 0
#endif

#define RD_BUF 8192

typedef struct {
    FILE *f;
    uint8_t *buf;
    int pos, len;
    const volatile bool *cancel;
    uint16_t *out;
    int ow, oh;
    int sw, sh;
    int orient;
    unsigned blocks;
} jpg_ctx_t;

static unsigned int jin(JDEC *jd, uint8_t *dst, unsigned int n) {
    jpg_ctx_t *c = (jpg_ctx_t *)jd->device;
    if (c->cancel && *c->cancel) return 0;
    unsigned int done = 0;
    while (done < n) {
        if (c->pos >= c->len) {
            if (!dst) {
                if (fseek(c->f, (long)(n - done), SEEK_CUR) != 0) break;
                done = n;
                break;
            }
            c->len = (int)fread(c->buf, 1, RD_BUF, c->f);
            c->pos = 0;
            if (c->len <= 0) { c->len = 0; break; }
        }
        unsigned int take = (unsigned int)(c->len - c->pos);
        if (take > n - done) take = n - done;
        if (dst) memcpy(dst + done, c->buf + c->pos, take);
        c->pos += (int)take;
        done += take;
    }
    return done;
}

static unsigned int jout(JDEC *jd, void *bitmap, JRECT *rc) {
    jpg_ctx_t *c = (jpg_ctx_t *)jd->device;
    if (c->cancel && *c->cancel) return 0;
    int w = rc->right - rc->left + 1;
    int h = rc->bottom - rc->top + 1;
    c->blocks++;
    if (c->blocks == 1 || (c->blocks & 0x1FF) == 0) {
        vlog_trace(TAG, "decode block #%u rect x%d..%d y%d..%d (picture %dx%d)", c->blocks, (int)rc->left, (int)rc->right,
                   (int)rc->top, (int)rc->bottom, c->sw, c->sh);
    }
    for (int y = 0; y < h; y++) {
        int sy = rc->top + y;
        if (sy >= c->sh) break;
        for (int x = 0; x < w; x++) {
            int sx = rc->left + x;
            if (sx >= c->sw) break;
            uint16_t px = jpx_get(bitmap, y * w + x);
#if IMG_JPEG_SWAP_BYTES
            px = (uint16_t)((px << 8) | (px >> 8));
#endif
            int dx, dy;
            switch (c->orient) {
            case 2:  dx = c->sw - 1 - sx; dy = sy; break;
            case 3:  dx = c->sw - 1 - sx; dy = c->sh - 1 - sy; break;
            case 4:  dx = sx;             dy = c->sh - 1 - sy; break;
            case 5:  dx = sy;             dy = sx; break;
            case 6:  dx = c->sh - 1 - sy; dy = sx; break;
            case 7:  dx = c->sh - 1 - sy; dy = c->sw - 1 - sx; break;
            case 8:  dx = sy;             dy = c->sw - 1 - sx; break;
            default: dx = sx;             dy = sy; break;
            }
            c->out[(size_t)dy * c->ow + dx] = px;
        }
    }
    return 1;
}

static int exif_orientation(FILE *f) {
    uint8_t b[4];
    rewind(f);
    if (fread(b, 1, 2, f) != 2 || b[0] != 0xFF || b[1] != 0xD8) return 1;
    for (int guard = 0; guard < 64; guard++) {
        if (fread(b, 1, 4, f) != 4 || b[0] != 0xFF) return 1;
        int marker = b[1];
        int len = (b[2] << 8) | b[3];
        if (marker == 0xDA || marker == 0xD9 || len < 2) return 1;
        if (marker == 0xE1 && len >= 16) {
            int n = len - 2;
            if (n > 4096) n = 4096;
            uint8_t *t = (uint8_t *)img_alloc((size_t)n);
            if (!t) return 1;
            int got = (int)fread(t, 1, (size_t)n, f);
            int orient = 1;
            if (got >= 14 && memcmp(t, "Exif\0\0", 6) == 0) {
                const uint8_t *tf = t + 6;
                int tl = got - 6;
                bool le = (tf[0] == 'I');
                #define RD16(p) (le ? ((p)[0] | ((p)[1] << 8)) : (((p)[0] << 8) | (p)[1]))
                #define RD32(p) (le ? ((uint32_t)(p)[0] | ((uint32_t)(p)[1] << 8) | ((uint32_t)(p)[2] << 16) | ((uint32_t)(p)[3] << 24)) \
                                    : (((uint32_t)(p)[0] << 24) | ((uint32_t)(p)[1] << 16) | ((uint32_t)(p)[2] << 8) | (uint32_t)(p)[3]))
                if (tl >= 8 && (tf[0] == 'I' || tf[0] == 'M')) {
                    uint32_t ifd = RD32(tf + 4);
                    if (ifd + 2 <= (uint32_t)tl) {
                        int cnt = RD16(tf + ifd);
                        for (int i = 0; i < cnt; i++) {
                            uint32_t e = ifd + 2 + (uint32_t)i * 12;
                            if (e + 12 > (uint32_t)tl) break;
                            if (RD16(tf + e) == 0x0112) {
                                int v = RD16(tf + e + 8);
                                if (v >= 1 && v <= 8) orient = v;
                                break;
                            }
                        }
                    }
                }
                #undef RD16
                #undef RD32
            }
            img_free(t);
            return orient;
        }
        if (fseek(f, len - 2, SEEK_CUR) != 0) return 1;
    }
    return 1;
}

img_err_t img_load_jpeg(FILE *f, img_opts_t *o, img_t *out) {
    memset(out, 0, sizeof(*out));
    jpg_ctx_t c;
    memset(&c, 0, sizeof(c));
    c.f = f;
    c.cancel = o ? o->cancel : NULL;
    vlog_trace(TAG, "jpeg: reading EXIF orientation");
    c.orient = exif_orientation(f);
    vlog_trace(TAG, "jpeg: EXIF orientation %d", c.orient);
    rewind(f);

    const size_t POOL = 16 * 1024;
    c.buf = (uint8_t *)img_alloc(RD_BUF);
    uint8_t *pool = (uint8_t *)img_alloc(POOL);
    JDEC jd;
    img_err_t err = IMG_OK;
    const char *why = NULL;

    vlog_trace(TAG, "jpeg: read buffer %p, tjpgd pool %p (%u B)", (void *)c.buf, (void *)pool, (unsigned)POOL);
    if (!c.buf || !pool) { why = "Out of memory"; err = IMG_ERR_MEM; goto done; }

    vlog_trace(TAG, "jpeg: ROM tjpgd JD_FORMAT=%d (%d bytes/pixel)", (int)JD_FORMAT, (int)JPX_BYTES_PER_PIXEL);
    vlog_trace(TAG, "jpeg: jd_prepare");
    JRESULT rc = jd_prepare(&jd, jin, pool, POOL, &c);
    vlog_trace(TAG, "jpeg: jd_prepare -> %d, %ux%u", (int)rc, rc == JDR_OK ? (unsigned)jd.width : 0u,
               rc == JDR_OK ? (unsigned)jd.height : 0u);
    if (rc != JDR_OK) {
        if (c.cancel && *c.cancel) { why = "Cancelled"; err = IMG_ERR_CANCELLED; }
        else if (rc == JDR_FMT3) { why = "Progressive JPEG not supported"; err = IMG_ERR_UNSUPPORTED; }
        else { why = "Corrupt or unsupported JPEG"; err = IMG_ERR_FORMAT; }
        goto done;
    }

    size_t budget = (o && o->max_bytes) ? o->max_bytes : img_default_budget();
    int w = jd.width, h = jd.height, scale = 0;
    while (scale < 3 && ((size_t)((w + (1 << scale) - 1) >> scale) * (size_t)((h + (1 << scale) - 1) >> scale) * 2 > budget))
        scale++;
    c.sw = (w + (1 << scale) - 1) >> scale;
    c.sh = (h + (1 << scale) - 1) >> scale;
    bool swap = (c.orient >= 5);
    c.ow = swap ? c.sh : c.sw;
    c.oh = swap ? c.sw : c.sh;
    if ((size_t)c.ow * c.oh * 2 > budget) { why = "Picture too large for memory"; err = IMG_ERR_MEM; goto done; }

    vlog_trace(TAG, "jpeg: scale 1/%d, decoded %dx%d, output %dx%d, %u B, budget %u B", 1 << scale, c.sw, c.sh, c.ow, c.oh,
               (unsigned)((size_t)c.ow * c.oh * 2), (unsigned)budget);
    c.out = (uint16_t *)img_alloc((size_t)c.ow * c.oh * 2);
    vlog_trace(TAG, "jpeg: output buffer %p", (void *)c.out);
    if (!c.out) { why = "Out of memory"; err = IMG_ERR_MEM; goto done; }
    memset(c.out, 0, (size_t)c.ow * c.oh * 2);

    vlog_trace(TAG, "jpeg: jd_decomp start");
    rc = jd_decomp(&jd, jout, (uint8_t)scale);
    vlog_trace(TAG, "jpeg: jd_decomp -> %d after %u blocks", (int)rc, c.blocks);
    if (rc != JDR_OK) {
        if (c.cancel && *c.cancel) { why = "Cancelled"; err = IMG_ERR_CANCELLED; }
        else { why = "JPEG decode failed"; err = IMG_ERR_DECODE; }
        goto done;
    }

done:
    vlog_trace(TAG, "jpeg: cleanup, result %d (%s)", (int)err, why ? why : "ok");
    img_free(c.buf);
    img_free(pool);
    if (err != IMG_OK) {
        if (c.out) img_free(c.out);
        if (o && why) { strncpy(o->msg, why, sizeof(o->msg) - 1); o->msg[sizeof(o->msg) - 1] = 0; }
        return err;
    }
    out->pix = c.out; out->w = c.ow; out->h = c.oh;
    return IMG_OK;
}