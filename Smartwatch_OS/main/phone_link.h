// File: Smartwatch_OS/main/phone_link.h
//
// Phone link: lets the EspWatch Link web app (running inside WebLauncher on an iPhone)
// talk to the watch.
//   1. Bluetooth LE GATT server (watch = peripheral, advertises as "EspWatch")
//   2. HTTP API on port 8080 (works on your Wi-Fi and on the watch's own Smartwatch_AP hotspot)
// Both carry the same small JSON commands: {"cmd":"time"|"wifi"|"ap", ...}
#ifndef PHONE_LINK_H
#define PHONE_LINK_H

#include <stdbool.h>

void phone_link_start(void);     // call once, after init_wifi()
bool phone_link_busy(void);       // a phone transfer/command happened in the last few seconds
bool phone_link_ble_connected(void);   // a phone is connected over BLE right now
bool phone_link_ble_up(void);    // NimBLE host is running and synced (camera_ble shares it)
void phone_link_status_changed(void);   // push the status JSON to a connected phone (e.g. the beeper stopped)

// Bluetooth on/off (Settings). ON by default; if the user switched it off, the NimBLE host and controller are not even
// started at boot until Bluetooth is switched on again. The choice is saved in NVS. phone_link_bt_set() returns at once; the switch happens in a
// background task (phone_link_bt_busy() is true meanwhile).
bool phone_link_bt_enabled(void);
void phone_link_bt_set(bool on);
bool phone_link_bt_busy(void);

// Bluetooth battery saver (phone app switch, saved in NVS, default ON). While a phone is connected and nothing is going on the
// watch asks the iPhone for a slow connection interval (see phone_link.c) and, with nobody connected, advertises slowly after the
// first 30 s. Any phone command / transfer / notification switches back to the fast interval for a few seconds.
bool phone_link_eco_enabled(void);
void phone_link_eco_set(bool on);
void phone_link_power_changed(void);   // Power saving switch changed: re-evaluate the Bluetooth battery saver
void phone_link_tk_changed(void);      // alarms / stopwatch changed: push the new list to the phone app (safe from any task)
void phone_link_wake(void);            // the screen was switched on: advertise fast again for a while (no phone connected)

#endif
