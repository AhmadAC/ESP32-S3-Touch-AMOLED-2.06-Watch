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
//     hold 0.8 s -> mute / un-mute
//     display off: wakes the display
#ifndef HARDWARE_BUTTON_H
#define HARDWARE_BUTTON_H

#include <stdbool.h>

extern volatile bool is_screen_on;

void init_hardware_button(void);

// Single place that turns the panel (and touch input) on or off.
void screen_set_on(bool on);

#endif // HARDWARE_BUTTON_H
