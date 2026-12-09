// File: Smartwatch_OS/main/ui_app.h
#ifndef UI_APP_H
#define UI_APP_H

#include <stdbool.h>
#include <stddef.h>
#include "lvgl.h"

extern lv_obj_t * tile_tools;
extern lv_obj_t * canvas;

void build_ui(void);
void trigger_return_home(void);
bool ui_is_camera_active(void);       // true while the camera tile is visible
void ui_reload_watchface(void);       // loads /sdcard/watchface.jpg (.png) onto the clock tile
// Re-reads /sdcard/CLOCK.JSN (font, colour, size, position of the hour/minute digits) and applies it.
// Safe from any task except the LVGL task. Returns false and fills msg when something could not be applied.
bool ui_reload_clock_style(char *msg, size_t msg_len);

// Used by the physical buttons (hardware_button.c). All of them take the LVGL lock themselves.
void ui_navigate_back(void);          // one level back: viewer -> folder -> app -> launcher
void ui_notify_volume_changed(void);  // refresh slider + show the volume pop-up
void ui_full_repaint(void);           // invalidate the whole screen (+ a second pass 300 ms later)
void ui_user_activity(void);          // reset the screen-off inactivity timer
void ui_set_input_enabled(bool on);   // enable/disable touch (off while the screen is dark)

// Power-button helpers (hardware_button.c)
bool ui_is_home_or_clock(void);       // launcher or clock screen with no app / overlay open
void ui_brightness_screen_show(void); // black screen with brightness slider and +-1 arrows; hides itself 2 s after the last touch
void ui_brightness_screen_hide(void);
bool ui_brightness_screen_active(void);
void ui_charge_screen_show(bool on);  // "screen off" while a charger is attached: charge arc + percentage (touch is disabled)
bool ui_charge_screen_active(void);

#endif // UI_APP_H