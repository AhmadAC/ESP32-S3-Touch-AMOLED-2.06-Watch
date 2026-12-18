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
void ui_clock_refresh_now(void);      // put the current time into the clock digits NOW (call before the screen is switched on)

// Power-button helpers (hardware_button.c)
bool ui_is_launcher_home(void);       // the app grid is showing (no app / overlay open); false on the clock face
/** True while the watch-face (clock) tile is showing and no app is open. BOOT must not change the volume there. */
bool ui_is_clock_face(void);
bool ui_is_home_or_clock(void);       // launcher or clock screen with no app / overlay open
void ui_brightness_screen_show(void); // black screen with brightness slider and +-1 arrows; hides itself 2 s after the last touch
void ui_brightness_screen_hide(void);
bool ui_brightness_screen_active(void);
void ui_charge_screen_show(bool on);  // "screen off" while a charger is attached: charge arc + percentage (touch is disabled)
bool ui_charge_screen_active(void);

// Phone-app remote control (phone_link.c). All of them take the LVGL lock themselves; call from a normal task, not the LVGL task.
bool        ui_remote_open(const char *name);   // "home" "clock" "settings" "camera" "files" "recorder" "hand" "car" "servo" "notify" "dog" "alarm" "stopwatch"
void        ui_remote_back(void);               // same as one POWER click: one level back
const char *ui_current_app(void);               // "home" "clock" "settings" "camera" "files" "ap" or an app name ("app" = opened by touch)
void        ui_app_name_set(const char *name);  // apps_hub.c clears it when an app closes
int         ui_screen_timeout_get(void);        // seconds, 0 = never
bool        ui_screen_timeout_set(int seconds); // 15 / 30 / 60 / 300 / 0
void        ui_settings_refresh(void);          // redraw the Settings switches after the phone changed Wi-Fi / power saving

#endif // UI_APP_H