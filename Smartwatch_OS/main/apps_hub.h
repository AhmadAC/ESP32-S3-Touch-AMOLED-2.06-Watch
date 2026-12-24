// File: Smartwatch_OS/main/apps_hub.h
//
// Small "app" framework for the extra launcher apps (Recorder, Hand, Car, Servo, Notify, Dog).
// Each app is a full-screen LVGL overlay with a Back button; only one can be open at a time.
// Everything here runs in the LVGL context (event callbacks / timers), so no extra locking is needed.
#ifndef APPS_HUB_H
#define APPS_HUB_H

#include <stdbool.h>
#include "lvgl.h"

// Launcher callbacks
void apps_open_recorder(lv_event_t *e);
void apps_open_hand(lv_event_t *e);
void apps_open_car(lv_event_t *e);
void apps_open_servo(lv_event_t *e);
void apps_open_servocar(lv_event_t *e);    // app_servocar.c: 4 x 360 servo car over ESP-NOW
void apps_open_notify(lv_event_t *e);   // app_notify.c: iPhone notifications (ANCS)
void apps_open_alarm(lv_event_t *e);       // app_alarm.c: alarm clock (alarms.c holds the data)
void apps_open_stopwatch(lv_event_t *e);   // app_stopwatch.c
void apps_open_battery(lv_event_t *e);     // app_battery.c: battery level and full battery test
void apps_open_dog(lv_event_t *e);      // app_dog.c: robot dog over ESP-NOW (drive screen + gesture screen)

// Used by ui_app.c / hardware_button.c
bool apps_back(void);               // close the open app (power button); false if none is open
bool apps_active(void);
bool apps_keep_screen_on(void);     // Hand / Car / Dog: the screen must not time out while driving
bool apps_busy(void);               // recording or ESP-NOW running: do not enter low-power mode

// Used by the app modules
lv_obj_t *apps_begin(const char *title, lv_color_t accent, void (*on_close)(void), bool keep_awake);
lv_obj_t *apps_status_label(void);  // right side of the header
void apps_close(void);
lv_obj_t *apps_button(lv_obj_t *parent, int x, int y, int w, int h, lv_color_t col,
                      const char *text, const lv_font_t *font);

#endif
