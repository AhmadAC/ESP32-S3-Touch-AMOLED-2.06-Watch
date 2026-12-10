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
bool phone_link_ble_up(void);    // NimBLE host is running and synced (camera_ble shares it)
void phone_link_status_changed(void);   // push the status JSON to a connected phone (e.g. the beeper stopped)

// Bluetooth on/off (Settings). OFF at boot: the NimBLE host and controller are not even started until the user
// switches Bluetooth on. The choice is saved in NVS. phone_link_bt_set() returns at once; the switch happens in a
// background task (phone_link_bt_busy() is true meanwhile).
bool phone_link_bt_enabled(void);
void phone_link_bt_set(bool on);
bool phone_link_bt_busy(void);

#endif
