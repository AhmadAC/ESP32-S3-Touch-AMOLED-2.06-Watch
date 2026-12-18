// File: Smartwatch_OS/main/hardware_button.h
//
// Controls (two physical buttons):
//   POWER (AXP2101 key)
//     display on : 1 quick click  -> display off on the home / clock screen, otherwise previous page / go back
//                  3 quick clicks -> brightness screen (slider + arrows); back to display off 2 s after the last touch
//     display off on a charger: dimmed charging screen (arc + percentage) instead of a dark panel
//                  2 quick clicks -> display off
//                  hold 0.5 s while a song is playing -> display off, the song keeps playing
//                      (when the playlist has ended and the display is off the watch enters low-power
//                       mode, see low_power.h; any button wakes it)
//     display off: any click      -> wake the display (click is not passed on)
//   BOOT (GPIO0)
//     1 click  -> volume up      2 clicks -> volume down
//     (picture viewer open: 1 click -> previous picture, 2 quick clicks -> next picture)
//     (video player open: 1 click -> play / pause, volume is not changed)
//     (Dog app open: 1 click -> switch between the drive screen and the gesture screen, volume is not changed)
//     (USB cable attached, clock / home screen: 1 click -> SD card shows up as a USB drive on the computer,
//      volume is not changed; while the drive is on, 1 click -> back to the watch. See usb_drive.h)
//     (clock face: 1 click -> display off; hold 0.8 s still does nothing there)
//     hold 0.8 s -> mute / un-mute
//     display off: wakes the display
//   USB cable attached: the watch also answers a serial REPL on its USB port (set the time from the computer, enter the
//   bootloader). See usb_console.h.
#ifndef HARDWARE_BUTTON_H
#define HARDWARE_BUTTON_H

#include <stdbool.h>

extern volatile bool is_screen_on;

void init_hardware_button(void);

// Single place that turns the panel (and touch input) on or off.
void screen_set_on(bool on);

// Software shutdown (Settings > Shut down): screen dark, then the PMU cuts the power. Returns at once.
// Power back on with the power key. If the PMU keeps the supply up (USB attached) the watch just turns its display off.
void watch_shutdown(void);

// Charging screen on/off (saved in NVS, default on). Off: "screen off" on a charger is really dark.
bool charge_screen_enabled(void);
void charge_screen_set(bool on);

#endif // HARDWARE_BUTTON_H
