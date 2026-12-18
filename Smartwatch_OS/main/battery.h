// File: Smartwatch_OS/main/battery.h
#ifndef BATTERY_H
#define BATTERY_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"

typedef struct {
    float alpha;             // Filtering factor (e.g., 0.05f). Smaller = smoother, slower.
    float filtered_voltage;  // Smoothed battery voltage in Volts
    bool is_initialized;     // Flag to check if we need to seed the filter
} battery_tracker_t;

typedef struct {
    bool  present;       // A battery is connected
    bool  vbus_good;     // USB / charger power is attached
    bool  charging;      // Battery is actively charging
    bool  charge_done;   // Charger finished (battery full, still on USB)
    float voltage;       // Smoothed battery voltage (V)
    int   percent;       // 0..100, or -1 if unknown
} battery_status_t;

// Reads the PMU once and fills `out`. Returns false if the PMU couldn't be read
// (keep showing the previous value in that case).
// out->percent is THE battery number of the watch: smoothed, never jumps (see battery.c). `tracker` may be NULL;
// only its alpha is used, the filter state lives inside battery.c so every caller shares one value.
bool battery_poll(battery_tracker_t *tracker, battery_status_t *out);

// The same shared number for screens that do not poll themselves (charging arc, phone status).
// -1 = no battery / unknown. Safe from any task; it polls the PMU itself when the last poll is older than ~8 s.
int  battery_percent_shown(void);
int  battery_voltage_to_percent(float volts);
bool axp2101_is_vbus_good(void);
int  axp2101_get_gauge_percentage(void);   // -1 on I2C error

bool axp2101_power_off(void);              // soft power-off through the PMU (false if the I2C write failed)
bool axp2101_power_off(void);              // soft power-off through the PMU (false if the I2C write failed)
bool axp2101_init_pmu(i2c_master_bus_handle_t bus);
float axp2101_get_voltage(void);
bool axp2101_is_battery_present(void);
bool axp2101_is_charging(void);
bool axp2101_check_short_press(void);
// Power key event since the last call: 0 = none, 1 = short press, 2 = long press.
// Cheap (one I2C read) so it can be polled every ~20 ms from the button task.
int  axp2101_poll_power_key(void);

// Detailed power-key events (bit mask). DOWN/UP are the physical press/release edges, SHORT/LONG are the
// PMU's own classification (SHORT arrives on release, LONG after >= 1 s of holding).
#define PWR_KEY_EV_DOWN   0x01
#define PWR_KEY_EV_UP     0x02
#define PWR_KEY_EV_SHORT  0x04
#define PWR_KEY_EV_LONG   0x08
int  axp2101_poll_power_key_events(void);
uint8_t axp2101_get_internal_percentage(void);
void battery_update(battery_tracker_t *tracker, float *out_voltage, float *out_percentage);

#include <stddef.h>
// Raw PMU registers (battery test log). `len` consecutive registers starting at `reg`.
bool axp2101_read_regs(uint8_t reg, uint8_t *buf, size_t len);

#endif // BATTERY_H
