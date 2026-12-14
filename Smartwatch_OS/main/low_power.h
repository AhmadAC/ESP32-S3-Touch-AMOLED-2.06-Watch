// File: Smartwatch_OS/main/low_power.h
//
// Low-power mode: entered when the display is off and nothing is playing any more (e.g. the last song
// of the playlist has finished). It
//   * stops LVGL (its 2 ms tick would keep waking the CPU) AND suspends the LVGL task (it otherwise loops ~1000x/s),
//   * lets the CPU clock drop to 40 MHz and enables automatic light sleep (needs CONFIG_PM_ENABLE +
//     CONFIG_FREERTOS_USE_TICKLESS_IDLE, see sdkconfig.defaults),
//   * makes the button task poll slowly (low_power_poll_ms()).
// Any button press wakes the watch: screen_set_on(true) calls low_power_exit() first.
#ifndef LOW_POWER_H
#define LOW_POWER_H

#include <stdbool.h>
#include <stdint.h>

void     low_power_enter(void);       // call from a normal task (NOT from the LVGL task / with the LVGL lock held)
void     low_power_exit(void);        // idempotent, restores full speed + LVGL
bool     low_power_active(void);
bool     low_power_lvgl_suspended(void);   // low-power mode froze the LVGL task (battery test log column)

// "Power saving" setting (Settings screen, saved in NVS, ON by default). While it is on:
//   * the watch enters low-power mode as soon as the display is off and nothing is running,
//   * Wi-Fi uses maximum modem sleep (when Wi-Fi is switched on).
bool     power_saving_enabled(void);
void     power_saving_set(bool on);   // saves the choice and re-applies the Wi-Fi power-save mode
void     low_power_boost(bool on);    // while low-power is active: full CPU speed + no light sleep (phone transfer running)

#endif // LOW_POWER_H
