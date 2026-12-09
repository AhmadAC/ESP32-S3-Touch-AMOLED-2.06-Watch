// File: Smartwatch_OS/main/img_core.c
#include "img_core.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#include "verbose_log.h"
#else
#define vlog_trace(...) ((void)0)
#define vlog_heap(tag, where) ((void)0)
#endif

static const char *IMG_TAG = "IMG_CORE";

// =============================================================================
// Memory hooks
// =============================================================================
void *img_alloc(size_t n) {
#ifdef ESP_PLATFORM
    void *p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p ? p : malloc(n);
#else
    return malloc(n);
#endif
}

void img_free(void *p) { free(p); }

// Small hot buffers (inflate window): internal RAM is much faster than PSRAM.
static void *alloc_fast(size_t n) {
#ifdef ESP_PLATFORM
    void *p = heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    return p ? p : heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    return malloc(n);
#endif
}

size_t img_default_budget(void) {
#ifdef ESP_PLATFORM
    size_t big = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    size_t keep = 1024 * 1024;                 // leave room for LVGL, Wi-Fi, the view buffer ...
    size_t avail = (big > keep) ? big - keep : 256 * 1024;
    size_t cap = 4u * 1024 * 1024;
    return avail < cap ? avail : cap;
#else
    return 8u * 1024 * 1024;
#endif
}

void img_release(img_t *im) {
    if (im && im->pix) img_free(im->pix);
    if (im) { im->pix = NULL; im->w = im->h = 0; }
}

static void set_msg(img_opts_t *o, const char *m) {
    if (o) { strncpy(o->msg, m, sizeof(o->msg) - 1); o->msg[sizeof(o->msg) - 1] = 0; }
}

static inline bool cancelled(const img_opts_t *o) { return o && o->cancel && *o->cancel; }

static inline uint16_t pack565(unsigned r, unsigned g, unsigned b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// =============================================================================
// Streaming inflate (RFC 1951). 32 KB window, pulls input through a callback and
// pushes output in chunks, so a PNG of any size can be decoded row by row.
// =============================================================================
#define FAST_BITS 10
#define FAST_MASK ((1u << FAST_BITS) - 1)
#define WIN_SIZE  32768u
#define WIN_MASK  (WIN_SIZE - 1)
#define FLUSH_AT  8192u
#define IN_BUF    4096

typedef struct {
    uint16_t count[16];
    uint16_t symbol[288];
    uint16_t fast[1 << FAST_BITS];
} huff_t;

typedef struct {
    int  (*read)(void *ctx, uint8_t *dst, int max);        // 0 = end of input
    void  *rctx;
    int  (*sink)(void *ctx, const uint8_t *d, size_t n);   // 0 = stop
    void  *sctx;

    uint8_t  ibuf[IN_BUF];
    int      ipos, ilen;
    bool     in_eof;
    uint32_t bitbuf;
    int      bitcnt;
    int      fake;                                         // zero bits appended after EOF

    uint8_t *win;
    uint32_t wpos, flushed;
    bool     abort;

    huff_t   lit, dist, lenc;
} infl_t;

static inline void fill_bits(infl_t *s) {
    while (s->bitcnt <= 24) {
        if (s->ipos >= s->ilen) {
            s->ilen = s->in_eof ? 0 : s->read(s->rctx, s->ibuf, IN_BUF);
            s->ipos = 0;
            if (s->ilen <= 0) {
                s->ilen = 0; s->in_eof = true;
                s->bitcnt += 8; s->fake += 8;             // pad with zeros, detected later
                continue;
            }
        }
        s->bitbuf |= (uint32_t)s->ibuf[s->ipos++] << s->bitcnt;
        s->bitcnt += 8;
    }
}

static inline uint32_t get_bits(infl_t *s, int n) {
    if (n == 0) return 0;
    fill_bits(s);
    uint32_t v = s->bitbuf & ((1u << n) - 1);
    s->bitbuf >>= n;
    s->bitcnt -= n;
    return v;
}

static inline bool truncated(const infl_t *s) { return s->fake > s->bitcnt; }

static void flush_win(infl_t *s) {
    while (s->flushed != s->wpos) {
        uint32_t off = s->flushed & WIN_MASK;
        uint32_t n = s->wpos - s->flushed;
        if (n > WIN_SIZE - off) n = WIN_SIZE - off;
        if (!s->sink(s->sctx, s->win + off, n)) { s->abort = true; return; }
        s->flushed += n;
    }
}

static inline void put_byte(infl_t *s, uint8_t b) {
    s->win[s->wpos & WIN_MASK] = b;
    s->wpos++;
    if (s->wpos - s->flushed >= FLUSH_AT) flush_win(s);
}

static int huff_build(huff_t *h, const uint8_t *lens, int n) {
    memset(h->count, 0, sizeof(h->count));
    for (int i = 0; i < n; i++) h->count[lens[i]]++;
    h->count[0] = 0;
    int left = 1;
    for (int len = 1; len <= 15; len++) {
        left <<= 1;
        left -= h->count[len];
        if (left < 0) return -1;                            // over-subscribed
    }
    uint16_t offs[16];
    offs[1] = 0;
    for (int len = 1; len < 15; len++) offs[len + 1] = offs[len] + h->count[len];
    for (int i = 0; i < n; i++) if (lens[i]) h->symbol[offs[lens[i]]++] = (uint16_t)i;

    memset(h->fast, 0, sizeof(h->fast));
    int code = 0, idx = 0;
    for (int len = 1; len <= 15; len++) {
        for (int c = 0; c < h->count[len]; c++, idx++, code++) {
            if (len <= FAST_BITS) {
                int rev = 0;
                for (int b = 0; b < len; b++) if (code & (1 << b)) rev |= 1 << (len - 1 - b);
                uint16_t ent = (uint16_t)((len << 12) | h->symbol[idx]);
                for (int k = rev; k < (1 << FAST_BITS); k += (1 << len)) h->fast[k] = ent;
            }
        }
        code <<= 1;
    }
    return 0;
}

static int decode_sym(infl_t *s, const huff_t *h) {
    fill_bits(s);
    uint16_t e = h->fast[s->bitbuf & FAST_MASK];
    if (e) {
        int len = e >> 12;
        s->bitbuf >>= len;
        s->bitcnt -= len;
        return e & 0xFFF;
    }
    int code = 0, first = 0, index = 0;
    uint32_t bb = s->bitbuf;
    for (int len = 1; len <= 15; len++) {
        code |= (int)(bb & 1);
        bb >>= 1;
        int count = h->count[len];
        if (code - count < first) {
            s->bitbuf >>= len;
            s->bitcnt -= len;
            return h->symbol[index + (code - first)];
        }
        index += count;
        first += count;
        first <<= 1;
        code <<= 1;
    }
    return -1;
}

static const uint16_t LBASE[29] = {3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258};
static const uint8_t  LEXT[29]  = {0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0};
static const uint16_t DBASE[30] = {1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577};
static const uint8_t  DEXT[30]  = {0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};

static int inflate_codes(infl_t *s) {
    for (;;) {
        int sym = decode_sym(s, &s->lit);
        if (sym < 0) return -1;
        if (sym < 256) {
            put_byte(s, (uint8_t)sym);
        } else if (sym == 256) {
            return 0;
        } else {
            sym -= 257;
            if (sym >= 29) return -1;
            int len = LBASE[sym] + (int)get_bits(s, LEXT[sym]);
            int ds = decode_sym(s, &s->dist);
            if (ds < 0 || ds >= 30) return -1;
            uint32_t dist = DBASE[ds] + get_bits(s, DEXT[ds]);
            if (dist > s->wpos) return -1;
            for (int i = 0; i < len; i++) put_byte(s, s->win[(s->wpos - dist) & WIN_MASK]);
        }
        if (s->abort) return 1;
        if (truncated(s)) return -2;
    }
}

static int inflate_block_dynamic(infl_t *s) {
    static const uint8_t order[19] = {16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15};
    uint8_t lens[320];
    int nlen = (int)get_bits(s, 5) + 257;
    int ndist = (int)get_bits(s, 5) + 1;
    int ncode = (int)get_bits(s, 4) + 4;
    if (nlen > 286 || ndist > 30) return -1;
    memset(lens, 0, 19);
    for (int i = 0; i < ncode; i++) lens[order[i]] = (uint8_t)get_bits(s, 3);
    if (huff_build(&s->lenc, lens, 19) < 0) return -1;
    int idx = 0;
    uint8_t cl[320];
    while (idx < nlen + ndist) {
        int sym = decode_sym(s, &s->lenc);
        if (sym < 0) return -1;
        if (sym < 16) {
            cl[idx++] = (uint8_t)sym;
        } else {
            int rep, val = 0;
            if (sym == 16) {
                if (idx == 0) return -1;
                val = cl[idx - 1];
                rep = 3 + (int)get_bits(s, 2);
            } else if (sym == 17) {
                rep = 3 + (int)get_bits(s, 3);
            } else {
                rep = 11 + (int)get_bits(s, 7);
            }
            if (idx + rep > nlen + ndist) return -1;
            while (rep--) cl[idx++] = (uint8_t)val;
        }
        if (truncated(s)) return -2;
    }
    if (cl[256] == 0) return -1;
    if (huff_build(&s->lit, cl, nlen) < 0) return -1;
    if (huff_build(&s->dist, cl + nlen, ndist) < 0) return -1;
    return inflate_codes(s);
}

static int inflate_block_fixed(infl_t *s) {
    uint8_t lens[288];
    int i = 0;
    for (; i < 144; i++) lens[i] = 8;
    for (; i < 256; i++) lens[i] = 9;
    for (; i < 280; i++) lens[i] = 7;
    for (; i < 288; i++) lens[i] = 8;
    huff_build(&s->lit, lens, 288);
    for (i = 0; i < 30; i++) lens[i] = 5;
    huff_build(&s->dist, lens, 30);
    return inflate_codes(s);
}

// returns 0 = stream finished, 1 = sink asked to stop, <0 = corrupt / truncated
static int inflate_run(infl_t *s) {
    for (;;) {
        int last = (int)get_bits(s, 1);
        int type = (int)get_bits(s, 2);
        int r;
        if (type == 0) {
            int drop = s->bitcnt & 7;
            s->bitbuf >>= drop;
            s->bitcnt -= drop;
            uint32_t len = get_bits(s, 16), nlen = get_bits(s, 16);
            if ((len ^ 0xFFFF) != nlen) return -1;
            for (uint32_t i = 0; i < len; i++) {
                put_byte(s, (uint8_t)get_bits(s, 8));
                if (s->abort) return 1;
            }
            if (truncated(s)) return -2;
            r = 0;
        } else if (type == 1) {
            r = inflate_block_fixed(s);
        } else if (type == 2) {
            r = inflate_block_dynamic(s);
        } else {
            return -1;
        }
        if (r != 0) { if (r == 1) return 1; return r; }
        if (last) break;
    }
    flush_win(s);
    return s->abort ? 1 : 0;
}

// =============================================================================
// PNG
// =============================================================================
typedef struct {
    FILE *f;
    uint32_t idat_left;
    bool need_crc, idat_end;
} png_in_t;

static uint32_t be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static int png_read_idat(void *ctx, uint8_t *dst, int max) {
    png_in_t *p = (png_in_t *)ctx;
    while (p->idat_left == 0) {
        if (p->idat_end) return 0;
        uint8_t hd[8];
        if (p->need_crc) { if (fread(hd, 1, 4, p->f) != 4) { p->idat_end = true; return 0; } p->need_crc = false; }
        if (fread(hd, 1, 8, p->f) != 8 || memcmp(hd + 4, "IDAT", 4) != 0) { p->idat_end = true; return 0; }
        p->idat_left = be32(hd);
        p->need_crc = true;
    }
    int n = (uint32_t)max < p->idat_left ? max : (int)p->idat_left;
    size_t r = fread(dst, 1, (size_t)n, p->f);
    if (r == 0) { p->idat_end = true; return 0; }
    p->idat_left -= (uint32_t)r;
    return (int)r;
}

typedef struct {
    int w, h, bd, ct, bpp, stride;
    int k, ow, oh;
    uint8_t *cur, *prev, *rgb;
    uint32_t *acc;
    uint16_t *out;
    uint8_t pal[256][3];
    int fill, y;
    bool done, bad;
    const img_opts_t *opts;
} png_dec_t;

static inline int paeth(int a, int b, int c) {
    int p = a + b - c;
    int pa = abs(p - a), pb = abs(p - b), pc = abs(p - c);
    return (pa <= pb && pa <= pc) ? a : (pb <= pc ? b : c);
}

static bool png_unfilter(uint8_t ft, uint8_t *row, const uint8_t *prev, int n, int bpp) {
    switch (ft) {
    case 0: break;
    case 1: for (int i = bpp; i < n; i++) row[i] = (uint8_t)(row[i] + row[i - bpp]); break;
    case 2: for (int i = 0; i < n; i++) row[i] = (uint8_t)(row[i] + prev[i]); break;
    case 3:
        for (int i = 0; i < bpp && i < n; i++) row[i] = (uint8_t)(row[i] + (prev[i] >> 1));
        for (int i = bpp; i < n; i++) row[i] = (uint8_t)(row[i] + ((row[i - bpp] + prev[i]) >> 1));
        break;
    case 4:
        for (int i = 0; i < bpp && i < n; i++) row[i] = (uint8_t)(row[i] + prev[i]);
        for (int i = bpp; i < n; i++) row[i] = (uint8_t)(row[i] + paeth(row[i - bpp], prev[i], prev[i - bpp]));
        break;
    default: return false;
    }
    return true;
}

static inline uint8_t over_black(unsigned c, unsigned a) { return (uint8_t)((c * a + 127) / 255); }

static void png_to_rgb(const png_dec_t *p, const uint8_t *row, uint8_t *rgb) {
    int w = p->w;
    switch (p->ct) {
    case 2:
        if (p->bd == 8) memcpy(rgb, row, (size_t)w * 3);
        else for (int x = 0; x < w; x++) { rgb[3*x] = row[6*x]; rgb[3*x+1] = row[6*x+2]; rgb[3*x+2] = row[6*x+4]; }
        break;
    case 6:
        for (int x = 0; x < w; x++) {
            const uint8_t *q = row + x * (p->bd == 8 ? 4 : 8);
            unsigned a = (p->bd == 8) ? q[3] : q[6];
            int st = (p->bd == 8) ? 1 : 2;
            rgb[3*x]   = over_black(q[0], a);
            rgb[3*x+1] = over_black(q[st], a);
            rgb[3*x+2] = over_black(q[2*st], a);
        }
        break;
    case 4:
        for (int x = 0; x < w; x++) {
            const uint8_t *q = row + x * (p->bd == 8 ? 2 : 4);
            unsigned a = (p->bd == 8) ? q[1] : q[2];
            uint8_t g = over_black(q[0], a);
            rgb[3*x] = rgb[3*x+1] = rgb[3*x+2] = g;
        }
        break;
    case 0:
        for (int x = 0; x < w; x++) {
            unsigned v;
            if (p->bd == 8) v = row[x];
            else if (p->bd == 16) v = row[2 * x];
            else {
                int per = 8 / p->bd, sh = 8 - p->bd * (x % per + 1);
                v = ((row[x / per] >> sh) & ((1u << p->bd) - 1)) * 255 / ((1u << p->bd) - 1);
            }
            rgb[3*x] = rgb[3*x+1] = rgb[3*x+2] = (uint8_t)v;
        }
        break;
    case 3:
        for (int x = 0; x < w; x++) {
            unsigned idx;
            if (p->bd == 8) idx = row[x];
            else { int per = 8 / p->bd, sh = 8 - p->bd * (x % per + 1); idx = (row[x / per] >> sh) & ((1u << p->bd) - 1); }
            memcpy(rgb + 3 * x, p->pal[idx], 3);
        }
        break;
    }
}

static void png_emit_row(png_dec_t *p) {
    uint8_t *row = p->cur + 1;
    if (!png_unfilter(p->cur[0], row, p->prev, p->stride, p->bpp)) { p->bad = true; return; }
    png_to_rgb(p, row, p->rgb);
    memcpy(p->prev, row, (size_t)p->stride);

    int y = p->y;
    if (p->k == 1) {
        uint16_t *o = p->out + (size_t)y * p->ow;
        for (int x = 0; x < p->w; x++) o[x] = pack565(p->rgb[3*x], p->rgb[3*x+1], p->rgb[3*x+2]);
        return;
    }
    int k = p->k;
    for (int ox = 0; ox < p->ow; ox++) {
        int x0 = ox * k, n = p->w - x0 < k ? p->w - x0 : k;
        uint32_t r = 0, g = 0, b = 0;
        const uint8_t *q = p->rgb + 3 * x0;
        for (int i = 0; i < n; i++, q += 3) { r += q[0]; g += q[1]; b += q[2]; }
        p->acc[3*ox] += r; p->acc[3*ox+1] += g; p->acc[3*ox+2] += b;
    }
    if ((y + 1) % k == 0 || y == p->h - 1) {
        int rows = y % k + 1;
        uint16_t *o = p->out + (size_t)(y / k) * p->ow;
        for (int ox = 0; ox < p->ow; ox++) {
            int x0 = ox * k, n = p->w - x0 < k ? p->w - x0 : k;
            uint32_t d = (uint32_t)(n * rows);
            o[ox] = pack565(p->acc[3*ox] / d, p->acc[3*ox+1] / d, p->acc[3*ox+2] / d);
        }
        memset(p->acc, 0, (size_t)p->ow * 3 * sizeof(uint32_t));
    }
}

static int png_sink(void *ctx, const uint8_t *d, size_t n) {
    png_dec_t *p = (png_dec_t *)ctx;
    size_t need = (size_t)p->stride + 1;
    while (n) {
        if (p->y >= p->h) { p->done = true; return 0; }
        size_t take = need - (size_t)p->fill;
        if (take > n) take = n;
        memcpy(p->cur + p->fill, d, take);
        p->fill += (int)take; d += take; n -= take;
        if ((size_t)p->fill == need) {
            png_emit_row(p);
            if (p->bad) return 0;
            p->fill = 0;
            p->y++;
            if (p->y >= p->h) { p->done = true; return 0; }
            if ((p->y & 15) == 0 && p->opts && p->opts->cancel && *p->opts->cancel) return 0;
        }
    }
    return 1;
}

img_err_t img_load_png(FILE *f, img_opts_t *o, img_t *out) {
    uint8_t sig[8];
    memset(out, 0, sizeof(*out));
    if (fread(sig, 1, 8, f) != 8 || memcmp(sig, "\x89PNG\r\n\x1a\n", 8) != 0) {
        set_msg(o, "Not a PNG file");
        return IMG_ERR_FORMAT;
    }

    png_dec_t P;
    memset(&P, 0, sizeof(P));
    P.opts = o;
    bool have_ihdr = false, have_plte = false;
    uint8_t trns[256];
    int ntrns = 0;
    png_in_t in = {0};
    in.f = f;

    for (;;) {
        uint8_t hd[8];
        if (fread(hd, 1, 8, f) != 8) { set_msg(o, "PNG has no image data"); return IMG_ERR_FORMAT; }
        uint32_t len = be32(hd);
        if (!memcmp(hd + 4, "IDAT", 4)) {
            if (!have_ihdr) { set_msg(o, "PNG header missing"); return IMG_ERR_FORMAT; }
            in.idat_left = len;
            in.need_crc = true;
            break;
        }
        if (!memcmp(hd + 4, "IHDR", 4) && len >= 13) {
            uint8_t ih[13];
            if (fread(ih, 1, 13, f) != 13) return IMG_ERR_FORMAT;
            P.w = (int)be32(ih); P.h = (int)be32(ih + 4);
            P.bd = ih[8]; P.ct = ih[9];
            if (ih[10] != 0 || ih[11] != 0) { set_msg(o, "Bad PNG header"); return IMG_ERR_FORMAT; }
            if (ih[12] != 0) { set_msg(o, "Interlaced PNG not supported"); return IMG_ERR_UNSUPPORTED; }
            have_ihdr = true;
            fseek(f, (long)(len - 13) + 4, SEEK_CUR);
        } else if (!memcmp(hd + 4, "PLTE", 4) && len <= 768) {
            uint8_t pl[768];
            if (fread(pl, 1, len, f) != len) return IMG_ERR_FORMAT;
            for (uint32_t i = 0; i < len / 3; i++) memcpy(P.pal[i], pl + 3 * i, 3);
            have_plte = true;
            fseek(f, 4, SEEK_CUR);
        } else if (!memcmp(hd + 4, "tRNS", 4) && len <= 256) {
            ntrns = (int)len;
            if (fread(trns, 1, len, f) != len) return IMG_ERR_FORMAT;
            fseek(f, 4, SEEK_CUR);
        } else if (!memcmp(hd + 4, "IEND", 4)) {
            set_msg(o, "PNG has no image data");
            return IMG_ERR_FORMAT;
        } else {
            if (fseek(f, (long)len + 4, SEEK_CUR) != 0) return IMG_ERR_FORMAT;
        }
    }

    int chans;
    switch (P.ct) {
    case 0: chans = 1; if (P.bd != 1 && P.bd != 2 && P.bd != 4 && P.bd != 8 && P.bd != 16) chans = 0; break;
    case 2: chans = 3; if (P.bd != 8 && P.bd != 16) chans = 0; break;
    case 3: chans = 1; if (P.bd != 1 && P.bd != 2 && P.bd != 4 && P.bd != 8) chans = 0; break;
    case 4: chans = 2; if (P.bd != 8 && P.bd != 16) chans = 0; break;
    case 6: chans = 4; if (P.bd != 8 && P.bd != 16) chans = 0; break;
    default: chans = 0;
    }
    if (!chans || P.w <= 0 || P.h <= 0 || P.w > 60000 || P.h > 60000) {
        set_msg(o, "Unsupported PNG format");
        return IMG_ERR_UNSUPPORTED;
    }
    if (P.ct == 3) {
        if (!have_plte) { set_msg(o, "PNG palette missing"); return IMG_ERR_FORMAT; }
        for (int i = 0; i < 256 && i < ntrns; i++)
            for (int c = 0; c < 3; c++) P.pal[i][c] = over_black(P.pal[i][c], trns[i]);
    }

    int bits_pp = chans * P.bd;
    P.bpp = bits_pp >= 8 ? bits_pp / 8 : 1;
    P.stride = (int)(((size_t)P.w * bits_pp + 7) / 8);

    size_t budget = (o && o->max_bytes) ? o->max_bytes : img_default_budget();
    P.k = 1;
    for (;;) {
        P.ow = (P.w + P.k - 1) / P.k;
        P.oh = (P.h + P.k - 1) / P.k;
        if ((size_t)P.ow * P.oh * 2 <= budget || P.k >= 64) break;
        P.k++;
    }

    P.out = (uint16_t *)img_alloc((size_t)P.ow * P.oh * 2);
    P.cur = (uint8_t *)malloc((size_t)P.stride + 1);
    P.prev = (uint8_t *)calloc(1, (size_t)P.stride);
    P.rgb = (uint8_t *)malloc((size_t)P.w * 3);
    P.acc = P.k > 1 ? (uint32_t *)calloc((size_t)P.ow * 3, sizeof(uint32_t)) : NULL;
    infl_t *s = (infl_t *)calloc(1, sizeof(infl_t));
    uint8_t *win = (uint8_t *)alloc_fast(WIN_SIZE);

    img_err_t err = IMG_OK;
    if (!P.out || !P.cur || !P.prev || !P.rgb || (P.k > 1 && !P.acc) || !s || !win) {
        set_msg(o, "Out of memory");
        err = IMG_ERR_MEM;
        goto done;
    }
    memset(P.out, 0, (size_t)P.ow * P.oh * 2);

    s->read = png_read_idat; s->rctx = &in;
    s->sink = png_sink;      s->sctx = &P;
    s->win = win;

    // zlib header (2 bytes)
    uint32_t cmf = get_bits(s, 8), flg = get_bits(s, 8);
    if ((cmf & 0x0F) != 8 || ((cmf << 8) | flg) % 31 != 0 || (flg & 0x20)) {
        set_msg(o, "Corrupt PNG data");
        err = IMG_ERR_DECODE;
        goto done;
    }
    int r = inflate_run(s);
    if (cancelled(o)) { err = IMG_ERR_CANCELLED; set_msg(o, "Cancelled"); goto done; }
    if (P.bad || (r < 0 && P.y == 0)) { set_msg(o, "Corrupt PNG data"); err = IMG_ERR_DECODE; goto done; }
    // A truncated file keeps what was decoded; the rest stays black.

done:
    free(P.cur); free(P.prev); free(P.rgb); free(P.acc); free(s); free(win);
    if (err != IMG_OK) { img_free(P.out); return err; }
    out->pix = P.out; out->w = P.ow; out->h = P.oh;
    return IMG_OK;
}

// =============================================================================
// Sniffing loader
// =============================================================================
img_err_t img_load(const char *path, img_opts_t *o, img_t *out) {
    memset(out, 0, sizeof(*out));
    vlog_trace(IMG_TAG, "img_load: fopen %s", path);
    FILE *f = fopen(path, "rb");
    if (!f) { vlog_trace(IMG_TAG, "img_load: fopen failed"); set_msg(o, "Cannot open file"); return IMG_ERR_OPEN; }
    uint8_t m[4] = {0};
    size_t got = fread(m, 1, 4, f);
    rewind(f);
    vlog_trace(IMG_TAG, "img_load: magic %02X %02X %02X %02X (%u bytes read)", m[0], m[1], m[2], m[3], (unsigned)got);
    vlog_heap(IMG_TAG, "img_load");
    img_err_t e;
    if (got >= 4 && m[0] == 0x89 && m[1] == 'P') e = img_load_png(f, o, out);
    else if (got >= 2 && m[0] == 0xFF && m[1] == 0xD8) e = img_load_jpeg(f, o, out);
    else { set_msg(o, "Not a PNG or JPEG"); e = IMG_ERR_FORMAT; }
    fclose(f);
    vlog_trace(IMG_TAG, "img_load: done, result %d, picture %dx%d", (int)e, out->w, out->h);
    return e;
}

// =============================================================================
// Viewport renderer
// =============================================================================
float img_fit_scale(const img_t *im, int vw, int vh) {
    float sx = (float)vw / (float)im->w, sy = (float)vh / (float)im->h;
    return sx < sy ? sx : sy;
}

void img_view_fit(const img_t *im, img_view_t *v) {
    v->zoom = 1.0f;
    v->cx = im->w * 0.5f;
    v->cy = im->h * 0.5f;
}

void img_view_clamp(const img_t *im, int vw, int vh, img_view_t *v) {
    float s = img_fit_scale(im, vw, vh) * v->zoom;
    float hw = vw * 0.5f / s, hh = vh * 0.5f / s;
    if (im->w <= 2 * hw) v->cx = im->w * 0.5f;
    else if (v->cx < hw) v->cx = hw;
    else if (v->cx > im->w - hw) v->cx = im->w - hw;
    if (im->h <= 2 * hh) v->cy = im->h * 0.5f;
    else if (v->cy < hh) v->cy = hh;
    else if (v->cy > im->h - hh) v->cy = im->h - hh;
}

static inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

#define R5(p) (((p) >> 11) & 31u)
#define G6(p) (((p) >> 5) & 63u)
#define B5(p) ((p) & 31u)

void img_render(const img_t *im, const img_view_t *v, uint16_t *dst, int vw, int vh,
                int stride, img_quality_t q) {
    const float s = img_fit_scale(im, vw, vh) * v->zoom;
    const float step = 1.0f / s;
    const float x0 = v->cx - vw * 0.5f * step;
    const float y0 = v->cy - vh * 0.5f * step;

    int X0 = clampi((int)ceilf(-x0 * s - 0.5f), 0, vw);
    int X1 = clampi((int)ceilf((im->w - x0) * s - 0.5f), 0, vw);
    int Y0 = clampi((int)ceilf(-y0 * s - 0.5f), 0, vh);
    int Y1 = clampi((int)ceilf((im->h - y0) * s - 0.5f), 0, vh);
    if (X1 < X0) X1 = X0;
    if (Y1 < Y0) Y1 = Y0;

    const int32_t step_fx = (int32_t)(step * 65536.0f);
    const int32_t u_start = (int32_t)((x0 + 0.5f * step) * 65536.0f);
    const int maxx = im->w - 1, maxy = im->h - 1;

    int mode = 0;                          // 0 nearest, 1 bilinear, 2 box
    int n = 1;
    int32_t off[4] = {0, 0, 0, 0};
    if (q == IMG_Q_SMOOTH) {
        if (step <= 1.3f) mode = 1;
        else {
            mode = 2;
            n = (int)ceilf(step);
            if (n > 4) n = 4;
            for (int j = 0; j < n; j++) off[j] = (int32_t)((((j + 0.5f) / n) - 0.5f) * step * 65536.0f);
        }
    }

    for (int Y = 0; Y < vh; Y++) {
        uint16_t *d = dst + (size_t)Y * stride;
        if (Y < Y0 || Y >= Y1 || X0 >= X1) { memset(d, 0, (size_t)vw * 2); continue; }
        if (X0 > 0) memset(d, 0, (size_t)X0 * 2);
        if (X1 < vw) memset(d + X1, 0, (size_t)(vw - X1) * 2);

        int32_t vfx = (int32_t)((y0 + (Y + 0.5f) * step) * 65536.0f);
        int32_t u = u_start + X0 * step_fx;

        if (mode == 0) {
            const uint16_t *row = im->pix + (size_t)clampi(vfx >> 16, 0, maxy) * im->w;
            for (int X = X0; X < X1; X++, u += step_fx) d[X] = row[clampi(u >> 16, 0, maxx)];
        } else if (mode == 1) {
            int32_t vy = vfx - 32768;
            int iy = vy >> 16, fy = (vy >> 8) & 255;
            int iy0 = clampi(iy, 0, maxy), iy1 = clampi(iy + 1, 0, maxy);
            const uint16_t *r0 = im->pix + (size_t)iy0 * im->w;
            const uint16_t *r1 = im->pix + (size_t)iy1 * im->w;
            for (int X = X0; X < X1; X++, u += step_fx) {
                int32_t ux = u - 32768;
                int ix = ux >> 16, fx = (ux >> 8) & 255;
                int ix0 = clampi(ix, 0, maxx), ix1 = clampi(ix + 1, 0, maxx);
                uint32_t p00 = r0[ix0], p10 = r0[ix1], p01 = r1[ix0], p11 = r1[ix1];
                uint32_t w00 = (256 - fx) * (256 - fy), w10 = fx * (256 - fy);
                uint32_t w01 = (256 - fx) * fy,         w11 = fx * fy;
                uint32_t r = (R5(p00) * w00 + R5(p10) * w10 + R5(p01) * w01 + R5(p11) * w11) >> 16;
                uint32_t g = (G6(p00) * w00 + G6(p10) * w10 + G6(p01) * w01 + G6(p11) * w11) >> 16;
                uint32_t b = (B5(p00) * w00 + B5(p10) * w10 + B5(p01) * w01 + B5(p11) * w11) >> 16;
                d[X] = (uint16_t)((r << 11) | (g << 5) | b);
            }
        } else {
            const uint16_t *rows[4];
            for (int k = 0; k < n; k++) rows[k] = im->pix + (size_t)clampi((vfx + off[k]) >> 16, 0, maxy) * im->w;
            const uint32_t recip = 65536u / (uint32_t)(n * n);
            for (int X = X0; X < X1; X++, u += step_fx) {
                uint32_t r = 0, g = 0, b = 0;
                for (int j = 0; j < n; j++) {
                    int ix = clampi((u + off[j]) >> 16, 0, maxx);
                    for (int k = 0; k < n; k++) {
                        uint32_t p = rows[k][ix];
                        r += R5(p); g += G6(p); b += B5(p);
                    }
                }
                r = (r * recip + 32768) >> 16; g = (g * recip + 32768) >> 16; b = (b * recip + 32768) >> 16;
                if (r > 31) r = 31;
                if (g > 63) g = 63;
                if (b > 31) b = 31;
                d[X] = (uint16_t)((r << 11) | (g << 5) | b);
            }
        }
    }
}
