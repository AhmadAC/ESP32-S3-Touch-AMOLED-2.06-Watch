// File: Smartwatch_OS/main/alarms.h
//
// Alarm clock + stopwatch engines. They run without any screen: alarms use one esp_timer that wakes the watch (also out of
// low-power / light sleep) at the next alarm time; the stopwatch is just a start time on the esp_timer clock.
// The watch apps (app_alarm.c, stopwatch.c) and the phone link (phone_link.c) are only front ends for these functions.
#ifndef ALARMS_H
#define ALARMS_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

// ------------------------------------------------------------------ alarms
#define ALARM_MAX          10
#define ALARM_LABEL_MAX    16
#define ALARM_SNOOZE_MIN   5
#define ALARM_RING_SECONDS 60

typedef struct {
    uint8_t id;                         // 1..255, assigned by alarms_add (stable until removed)
    bool    enabled;
    uint8_t hour, min;                  // local time
    uint8_t days;                       // bit0 = Sunday ... bit6 = Saturday; 0 = once (disables itself after ringing)
    char    label[ALARM_LABEL_MAX + 1];
} alarm_t;

void alarms_init(void);                                 // load from NVS, arm the timer (call once at boot, after the time zone is set)
int  alarms_count(void);
bool alarms_get_at(int index, alarm_t *out);            // index 0..count-1, in the order they were added
bool alarms_get(uint8_t id, alarm_t *out);
int  alarms_add(const alarm_t *a);                      // returns the new id, or -1 (full / invalid)
bool alarms_update(const alarm_t *a);                   // by a->id
bool alarms_remove(uint8_t id);
bool alarms_set_enabled(uint8_t id, bool on);
uint32_t alarms_version(void);                          // changes whenever the list changes (UIs poll this)
void alarms_reschedule(void);                           // the clock was set: re-arm the timer
void alarms_describe_days(uint8_t days, char *out, size_t n);   // "Once" "Every day" "Mon Tue Wed" ...

bool alarm_ringing(void);
void alarm_stop(void);                                  // dismiss (any watch button, phone, tap)
void alarm_snooze(void);                                // ring again in ALARM_SNOOZE_MIN minutes
bool alarm_test(void);                                  // ring now (phone "Test")

// ------------------------------------------------------------------ stopwatch
#define SW_LAPS_MAX 20

void     sw_start(void);
void     sw_stop(void);
void     sw_reset(void);                                // stops, zeroes, clears the laps
bool     sw_lap(void);                                  // false when not running or the list is full
void     sw_laps_clear(void);
bool     sw_running(void);
uint32_t sw_elapsed_ms(void);
int      sw_lap_count(void);
uint32_t sw_lap_total_ms(int index);                    // elapsed time at the moment of lap #index+1
uint32_t sw_version(void);                              // changes on start / stop / lap / reset

#endif
