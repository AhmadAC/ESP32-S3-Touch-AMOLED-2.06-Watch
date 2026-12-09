// File: Smartwatch_OS/main/display_guard.h
//
// The QSPI AMOLED driver sometimes drops a flush ("spi transmit (queue) color failed",
// typically while Wi-Fi/BLE/SD/audio are busy). LVGL believes the area was drawn, so
// the old pixels stay on the glass until something else redraws them.
//
// display_guard watches for those errors and asks the UI for one full repaint once the
// burst is over (with back-off if errors keep coming), and prints ONE summary line per
// burst instead of a line per dropped flush.
#ifndef DISPLAY_GUARD_H
#define DISPLAY_GUARD_H

#include <stdbool.h>
#include <stdint.h>

void     display_guard_init(void);            // call once, before the UI starts drawing
bool     display_guard_take_repaint(void);    // poll from the UI timer: true = invalidate the screen now
uint32_t display_guard_error_count(void);     // total dropped flushes since boot

#endif // DISPLAY_GUARD_H
