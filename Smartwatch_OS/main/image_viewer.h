// File: Smartwatch_OS/main/image_viewer.h
//
// Full-screen picture viewer (JPG / JPEG / PNG).
//   * opens "fitted": the whole picture, aspect ratio kept, inside the watch screen
//   * double-tap  -> zoom in around the tapped point; drag with one finger to pan
//   * double-tap again -> back to the fitted view
//   * swipe left / right  -> next / previous picture in the same folder (wraps around)
//   * BOOT button (see hardware_button.c): 1 click -> previous, 2 quick clicks -> next
//   * the X button (top right) or the POWER button (ui_navigate_back) closes it
// All functions must be called with the LVGL lock held (i.e. from LVGL events).
#ifndef IMAGE_VIEWER_H
#define IMAGE_VIEWER_H

#include <stdbool.h>
#include "lvgl.h"

void image_viewer_open(lv_obj_t *parent, const char *path);
void image_viewer_close(void);
bool image_viewer_is_open(void);

// Move through the pictures of the folder (+1 next, -1 previous). Safe to call from any task:
// it takes the LVGL lock itself. Does nothing when the viewer is closed or the folder has
// only one picture.
void image_viewer_navigate(int delta);

#endif // IMAGE_VIEWER_H
