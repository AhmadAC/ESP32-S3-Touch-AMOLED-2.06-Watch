// File: Smartwatch_OS/main/launcher_icons.h
#ifndef LAUNCHER_ICONS_H
#define LAUNCHER_ICONS_H

#include "lvgl.h"

typedef void (*launcher_cb_t)(lv_event_t * e);

// Draws the home-screen app grid (Clock, Camera, Settings, Files, Recorder, Hand, Car, Servo) on `parent`.
// The grid is taller than the screen: it scrolls vertically.
// Every icon is built from plain LVGL shapes (rounded rectangles, circles and
// rings), so nothing depends on bitmap assets, image decoders or font glyphs.
void launcher_icons_create(lv_obj_t * parent,
                           launcher_cb_t on_clock,
                           launcher_cb_t on_camera,
                           launcher_cb_t on_settings,
                           launcher_cb_t on_files,
                           launcher_cb_t on_recorder,
                           launcher_cb_t on_hand,
                           launcher_cb_t on_car,
                           launcher_cb_t on_servo);

#endif // LAUNCHER_ICONS_H
