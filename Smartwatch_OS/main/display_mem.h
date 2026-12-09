// File: Smartwatch_OS/main/display_mem.h
//
// Why this exists
// ---------------
// The panel is driven over QSPI. When LVGL hands the driver a pixel buffer that is not
// DMA-capable internal RAM (or is not cache-line aligned, as PSRAM partial-flush chunks
// usually are), the SPI driver silently allocates a *bounce buffer* in internal DMA RAM for
// every flush, as large as the chunk (~41 KB for 410 x 50 RGB565). That needs one contiguous
// free block that big.
//
// Boot leaves an 80 KB block, but the SD card driver, the MP3 task stack and the I2S
// driver carve it up. From then on every big flush fails with
//     "spi transmit (queue) color failed"
// and LVGL believes the area was drawn.
//
// Fix: right after the display starts (heap still unfragmented), give LVGL its own small
// draw buffers in internal DMA RAM. A flush then needs NO allocation at all.
//
// IMPORTANT: there must be TWO of them (double buffering).
// With a single buffer LVGL starts rendering the next chunk into the very memory the SPI DMA
// is still reading from. With two buffers LVGL always renders into the buffer that is NOT in flight.
#ifndef DISPLAY_MEM_H
#define DISPLAY_MEM_H

#include <stdbool.h>
#include "lvgl.h"

// 1 = replace the BSP draw buffers with two internal-DMA ones (default).
// 0 = leave the BSP buffers alone.
#ifndef DISPLAY_MEM_ENABLE
#define DISPLAY_MEM_ENABLE 1
#endif

// Rows per LVGL render chunk. 410 px * 16 rows * 2 B = ~13.1 KB per buffer, ~26.2 KB for the pair.
#define DISPLAY_DRAW_ROWS 16

// Call once, with the LVGL lock held, right after bsp_display_start() and before anything
// else (SD card, audio, Wi-Fi, BLE) allocates internal RAM. Returns false if the buffers
// could not be installed (the BSP's own buffers stay in use in that case).
bool display_mem_install_draw_buffer(lv_display_t *disp);

#endif // DISPLAY_MEM_H