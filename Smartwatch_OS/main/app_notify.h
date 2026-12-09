// File: Smartwatch_OS/main/app_notify.h
//
// Notification UI for the iPhone notifications received through ANCS (ancs_client.c):
//   * a pop-up banner on lv_layer_top() (app name, title, message, time, [Mute app] [Close])
//   * the "Notify" launcher app: history list -> detail (mute / delete) and an "Apps" screen with one switch per app
// Everything here runs in the LVGL context (hold the display lock when calling notify_ui_banner()).
#ifndef APP_NOTIFY_H
#define APP_NOTIFY_H

#include "ancs_client.h"

void notify_ui_banner(const ancs_notif_t *n);   // show / replace the banner (auto-hides after ~8 s)

// apps_open_notify(lv_event_t *) is declared in apps_hub.h like the other launcher apps.

#endif
