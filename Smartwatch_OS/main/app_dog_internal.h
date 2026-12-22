// File: Smartwatch_OS/main/app_dog_internal.h
//
// Private contract between app_dog.c (radio, drive / sensor logic, state) and app_dog_ui.c (the scrolling screen).
// app_dog.c owns every piece of state and never touches a widget; app_dog_ui.c owns every widget and only talks to
// app_dog.c through the functions below. Everything here is called from the LVGL thread.
#ifndef APP_DOG_INTERNAL_H
#define APP_DOG_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>
#include "lvgl.h"

// ---- obstacle sensor settings (same choices as the web app) ----
#define DOG_SENSOR_TH_MIN   5       // cm
#define DOG_SENSOR_TH_MAX   100     // cm
#define DOG_SENSOR_TH_DEF   20      // cm

enum { DOG_TA_SIT = 0, DOG_TA_STOP, DOG_TA_BACK, DOG_TA_NONE, DOG_TA_COUNT };     // tripped action
enum { DOG_CA_STAND = 0, DOG_CA_FWD, DOG_CA_NONE, DOG_CA_COUNT };                 // cleared action
enum { DOG_AU_TONE = 0, DOG_AU_BARK, DOG_AU_MUTE, DOG_AU_COUNT };                 // tripped / cleared audio
enum { DOG_SENS_TRIP_ACT = 0, DOG_SENS_TRIP_AUD, DOG_SENS_CLEAR_ACT, DOG_SENS_CLEAR_AUD };   // which setting to cycle

enum { DOG_GYRO_OFF = 0, DOG_GYRO_CALIB, DOG_GYRO_RUN, DOG_GYRO_MISSING };

// state of the sensor GPIO pins page
enum { DOG_PINSTAT_LOADING = 0, DOG_PINSTAT_READY, DOG_PINSTAT_SAVING, DOG_PINSTAT_SAVED,
       DOG_PINSTAT_BAD_GPIO, DOG_PINSTAT_SAME, DOG_PINSTAT_USED_SERVO, DOG_PINSTAT_USED_AUDIO,
       DOG_PINSTAT_NVS_FAIL, DOG_PINSTAT_NO_ANSWER };

// Snapshot of everything the screen shows. Filled by app_dog_get_view().
typedef struct {
    bool    link_ok;        // ESP-NOW started
    bool    linked;         // the dog answers
    bool    gyro_on;
    uint8_t axis;           // gyro steering axis: 0 roll, 1 pitch, 2 yaw
    bool    tripped;        // the watch-side obstacle logic is in the "tripped" state
    uint8_t chan;           // Wi-Fi channel of the radio
    uint8_t dist;           // cm, 255 = unknown
    uint8_t vol;            // dog speaker volume 0..100, 255 = unknown
    uint8_t flags;          // DOG_FLAG_* from the last STATUS
    uint8_t speed;          // 20..100
    int     gyro_state;     // DOG_GYRO_*
    int8_t  g_pitch, g_steer;
    uint8_t th;             // safety halt threshold, cm
    uint8_t trip_act, trip_aud, clear_act, clear_aud;
    bool    pins_known;     // pin_trig / pin_echo were reported by the dog
    uint8_t pin_trig, pin_echo;
    int     pins_state;     // DOG_PINSTAT_*
} dog_view_t;

// ---------------------------------------------------------------- app_dog.c
void app_dog_get_view(dog_view_t *v);

// Queue a gesture (DOG_G_*, robot_link.h). Gestures are sent one after the other, 350 ms apart.
// Returns false when the dog is not linked (nothing is queued).
bool app_dog_send_gesture(uint8_t id);

void app_dog_stop(void);                      // STOP: stops walking and ends gyro mode
void app_dog_set_speed(uint8_t pct);          // 20..100
void app_dog_gyro_toggle(void);
void app_dog_gyro_zero(void);
void app_dog_gyro_axis_toggle(void);          // steering axis: roll -> pitch -> yaw

void app_dog_sensor_set_threshold(uint8_t cm);  // takes effect at once, not saved yet
void app_dog_sensor_save(void);                 // write the sensor settings to flash
void app_dog_sensor_cycle(int which);           // DOG_SENS_*: next option, saved

void app_dog_pins_open(void);                   // stops the dog and asks it for its sensor pins
void app_dog_pins_close(void);
bool app_dog_pins_save(uint8_t trig, uint8_t echo);   // false: not linked or a request is still running

// ---------------------------------------------------------------- app_dog_ui.c
// Builds the scrolling screen under the header of `root` (and the screen title). Call once per open.
void app_dog_ui_create(lv_obj_t *root);
void app_dog_ui_close(void);                  // forget every widget pointer (the hub deletes the widgets)
void app_dog_ui_tick(void);                   // every ~60 ms: toast time-out, screen title
void app_dog_ui_refresh(void);                // every ~180 ms: header status, readouts, button states
void app_dog_ui_next_section(void);           // BOOT button: scroll to the next section, wrap to the top

#endif // APP_DOG_INTERNAL_H
