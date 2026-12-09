// File: Smartwatch_OS/main/img_core.h
//
// Platform-independent picture pipeline for the image viewer:
//   * PNG decoder (own streaming inflate, any size, box-downscaled while decoding)
//   * JPEG loader (img_jpeg.c, ROM tjpgd, 1/1..1/8 scaling, EXIF rotation)
//   * viewport renderer (fit / zoom / pan, nearest while dragging, smooth when still)
// No LVGL in here, so it can be unit-tested on a PC.
#ifndef IMG_CORE_H
#define IMG_CORE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

typedef struct {
    uint16_t *pix;      // RGB565, LVGL native byte order, row-major
    int w, h;
} img_t;

typedef enum {
    IMG_OK = 0,
    IMG_ERR_OPEN,
    IMG_ERR_FORMAT,
    IMG_ERR_UNSUPPORTED,
    IMG_ERR_MEM,
    IMG_ERR_DECODE,
    IMG_ERR_CANCELLED
} img_err_t;

typedef struct {
    size_t max_bytes;                // budget for the decoded RGB565 picture
    const volatile bool *cancel;     // optional: set to true to abort a running decode
    char msg[64];                    // reason text when the result is not IMG_OK
} img_opts_t;

void  *img_alloc(size_t n);          // big buffers (PSRAM on the watch)
void   img_free(void *p);
size_t img_default_budget(void);     // how many bytes a decoded picture may use right now

img_err_t img_load(const char *path, img_opts_t *o, img_t *out);   // sniffs PNG / JPEG
img_err_t img_load_png(FILE *f, img_opts_t *o, img_t *out);
img_err_t img_load_jpeg(FILE *f, img_opts_t *o, img_t *out);       // img_jpeg.c
void      img_release(img_t *im);

// ---- viewport -------------------------------------------------------------------
typedef struct {
    float zoom;          // 1.0 = whole picture fitted into the viewport
    float cx, cy;        // picture pixel shown in the middle of the viewport
} img_view_t;

typedef enum { IMG_Q_FAST = 0, IMG_Q_SMOOTH = 1 } img_quality_t;

float img_fit_scale(const img_t *im, int vw, int vh);               // screen px per picture px at zoom 1
void  img_view_fit(const img_t *im, img_view_t *v);
void  img_view_clamp(const img_t *im, int vw, int vh, img_view_t *v);
void  img_render(const img_t *im, const img_view_t *v, uint16_t *dst, int vw, int vh,
                 int dst_stride_px, img_quality_t q);

#endif // IMG_CORE_H
