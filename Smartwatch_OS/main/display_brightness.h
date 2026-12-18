// File: Smartwatch_OS/main/display_brightness.h
//
// AMOLED brightness, controlled from the phone app (EspWatch Link -> Settings -> Watch brightness).
//   * level is a percent, 5..100 (never fully dark, so the screen cannot be "lost")
//   * default is BRIGHTNESS_DEFAULT (25 %): used on a fresh / erased watch and applied once after flashing this
//     firmware (see brightness_init), so a reboot or a reflash never starts at 100 %
//   * saved in NVS (namespace "smartwatch", key "bright") a moment after the last change
//   * re-applied every time the screen is switched on: bsp_display_backlight_on() resets the panel to full
//     brightness, so every place that used to call it now calls brightness_backlight_on() instead.
#ifndef DISPLAY_BRIGHTNESS_H
#define DISPLAY_BRIGHTNESS_H

#include <stdbool.h>

#define BRIGHTNESS_MIN      5
#define BRIGHTNESS_MAX      100
#define BRIGHTNESS_DEFAULT  25

void brightness_init(void);                 // loads the saved level from NVS (call once, after nvs_flash_init)
void brightness_flush(void);                // write a pending (not yet saved) level now: before shutdown / restart
int  brightness_get(void);                  // current level in percent
bool brightness_set(int percent, bool save);// applies it now; save = remember it (written to flash after ~1.5 s of quiet)
bool brightness_supported(void);            // false if the board support package has no bsp_display_brightness_set()
void brightness_preview(int percent);       // applies a level WITHOUT changing or saving the chosen one (dimmed charging screen)

void brightness_panel_sleep(bool sleep);    // panel sleep-in / sleep-out (needs the patched BSP, else no-op); idempotent

void brightness_backlight_on(void);         // bsp_display_backlight_on() + the saved level
void brightness_backlight_off(void);        // bsp_display_backlight_off()

#endif // DISPLAY_BRIGHTNESS_H
