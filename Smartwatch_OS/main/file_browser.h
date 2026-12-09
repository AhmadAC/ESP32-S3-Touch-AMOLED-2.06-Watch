// File: Smartwatch_OS/main/file_browser.h
//
// Paged directory list for the file explorer.
//
// The old list built one LVGL button (3 objects + a strdup) for up to 150 entries at once.
// Opening a photo folder therefore ate most of the free internal RAM, which is the same RAM the
// panel driver needs for its DMA transfers: flushes started to fail ("spi transmit (queue)
// color failed"), the picture froze or showed artifacts and the watch finally crashed.
//
// Now only PAGE_ENTRIES entries exist at any time (with Previous / Next page buttons), the
// buttons carry a small integer instead of a heap pointer (nothing to free, nothing to
// dangle) and every action runs from lv_async_call, so the clicked button is never deleted
// from inside its own event handler.
#ifndef FILE_BROWSER_H
#define FILE_BROWSER_H

#include <stdbool.h>
#include "lvgl.h"

typedef struct {
    void (*open_file)(const char *path);   // regular file clicked (LVGL lock held)
    void (*test_tone)(int kind);           // 0 = sine 1000 Hz, 1 = square 440 Hz
} file_browser_ops_t;

void        file_browser_attach(lv_obj_t *list, const file_browser_ops_t *ops);  // once, after the list exists
void        file_browser_show(void);        // (re)build the list for the current folder / page
bool        file_browser_back(void);        // previous page, else parent folder; false at the root page
const char *file_browser_dir(void);

#endif // FILE_BROWSER_H
