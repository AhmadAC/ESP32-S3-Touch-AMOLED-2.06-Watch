// File: Smartwatch_OS/main/battery_test.h
//
// Battery test logger (see the "Battery" app, app_battery.c). It runs in its own task, so it keeps logging with the
// screen off and in low-power mode, and it carries on after a reboot (state in NVS). Files on the SD card:
//   /sdcard/BATTERY/TESTnnn.CSV   one line per minute
//   /sdcard/BATTERY/TESTnnn.TXT   settings, PMU registers, power-management locks, task CPU time, events
#ifndef BATTERY_TEST_H
#define BATTERY_TEST_H

#include <stdbool.h>

typedef struct {
    bool running;
    bool quick_check;        // the first few minutes are still being measured
    int  number;             // TESTnnn
    int  samples;
    int  sleep_as_is;        // % of time in light sleep, -1 = not measured
    int  sleep_bt_off;       // the same with Bluetooth off, -1 = not measured
    char error[48];          // last problem, "" = none
} battery_test_status_t;

const char *battery_test_start(void);   // NULL = started, else the reason it could not start
void battery_test_stop(void);
void battery_test_resume(void);         // call once at boot, after sd_card_mount() and phone_link_start()
void battery_test_get(battery_test_status_t *out);

#endif // BATTERY_TEST_H
