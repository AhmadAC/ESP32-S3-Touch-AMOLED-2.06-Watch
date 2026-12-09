// File: Smartwatch_OS/main/jpeg_px.h
//
// Reads one pixel out of the bitmap that the ROM tjpgd hands to the output callback and
// returns it as LVGL-native RGB565 (the same layout pack565() in img_core.c produces).
//
// WHY THIS EXISTS: the ROM tjpgd is compiled with a fixed JD_FORMAT (see rom/tjpgd.h):
//   JD_FORMAT 0 -> RGB888, 3 bytes per pixel (R,G,B)     <- what the ESP32-S3 ROM uses
//   JD_FORMAT 1 -> RGB565, 1 word per pixel
// The old code always assumed RGB565 and read the 3-byte pixels as 16-bit words, which
// gives blocky, wrongly-coloured pictures. This follows whatever the header says, so it
// is right for either ROM build. Include AFTER "rom/tjpgd.h".
#ifndef JPEG_PX_H
#define JPEG_PX_H

#include <stddef.h>
#include <stdint.h>

#ifndef JD_FORMAT
#error "JD_FORMAT is not defined: include rom/tjpgd.h before jpeg_px.h"
#endif

#if JD_FORMAT == 0
#define JPX_BYTES_PER_PIXEL 3
#elif JD_FORMAT == 1
#define JPX_BYTES_PER_PIXEL 2
#else
#error "Unsupported JD_FORMAT"
#endif

static inline uint16_t jpx_pack565(unsigned r, unsigned g, unsigned b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// idx = pixel number inside the block bitmap (row * block_width + column)
static inline uint16_t jpx_get(const void *bitmap, int idx)
{
#if JD_FORMAT == 0
    const uint8_t *p = (const uint8_t *)bitmap + (size_t)idx * 3;
    return jpx_pack565(p[0], p[1], p[2]);
#else
    return ((const uint16_t *)bitmap)[idx];
#endif
}

#endif // JPEG_PX_H
