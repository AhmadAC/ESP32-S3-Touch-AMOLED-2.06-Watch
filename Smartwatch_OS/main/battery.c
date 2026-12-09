// File: Smartwatch_OS/main/battery.c
#include "battery.h"
#include "esp_log.h"
#include <stdlib.h>
#include <math.h>
#include <string.h>

static const char *TAG = "BATTERY_DRV";
static i2c_master_dev_handle_t axp_handle = NULL;

// Bounded timeout: the I2C bus is shared with the touch controller and RTC, and
// this code runs inside the LVGL timer, so never block forever (-1) on it.
#define AXP_I2C_TIMEOUT_MS 100

static inline bool axp_write(uint8_t reg, uint8_t val) {
    if (!axp_handle) return false;
    uint8_t data[2] = { reg, val };
    return i2c_master_transmit(axp_handle, data, sizeof(data), AXP_I2C_TIMEOUT_MS) == ESP_OK;
}

static inline bool axp_read_bytes(uint8_t reg, uint8_t *buf, size_t len) {
    if (!axp_handle) return false;
    return i2c_master_transmit_receive(axp_handle, &reg, 1, buf, len, AXP_I2C_TIMEOUT_MS) == ESP_OK;
}

static inline bool axp_read(uint8_t reg, uint8_t *val) {
    return axp_read_bytes(reg, val, 1);
}

// Make sure one regulator outputs `vsel` (the value of the voltage field under
// `vmask`) and is switched ON. It never switches anything OFF and never rewrites
// a value that is already correct, so a rail the AMOLED / touch / codec already
// depends on is never glitched after the panel has been initialised by the BSP.
static void axp_ensure_rail(const char *name, uint8_t vreg, uint8_t vmask, uint8_t vsel,
                            uint8_t en_reg, uint8_t en_bit) {
    uint8_t v = 0, en = 0;
    if (axp_read(vreg, &v) && (v & vmask) != vsel) {
        axp_write(vreg, (uint8_t)((v & ~vmask) | vsel));
        ESP_LOGI(TAG, "%s voltage corrected", name);
    }
    if (axp_read(en_reg, &en) && !(en & en_bit)) {
        axp_write(en_reg, (uint8_t)(en | en_bit));
        ESP_LOGI(TAG, "%s enabled", name);
    }
}

bool axp2101_init_pmu(i2c_master_bus_handle_t bus) {
    if (axp_handle != NULL) return true;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x34,
        .scl_speed_hz = 400000,
    };

    if (i2c_master_bus_add_device(bus, &dev_cfg, &axp_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to attach AXP2101 to I2C bus");
        axp_handle = NULL;
        return false;
    }

    uint8_t reg_val;
    
    // Enable Fuel Gauge (Bit 3) and Main Battery Charging (Bit 1)
    if (axp_read(0x18, &reg_val)) {
        axp_write(0x18, reg_val | 0x08 | 0x02);
        ESP_LOGI(TAG, "AXP2101 initialized and Fuel Gauge enabled!");
    } else {
        ESP_LOGW(TAG, "AXP2101 not responding at address 0x34");
        return false;
    }

    // Explicitly Enable Hardware Battery Detection
    if (axp_read(0x68, &reg_val)) {
        axp_write(0x68, reg_val | 0x01);
    }

    // Bypass TS (Thermistor) Pin - Forces PMU to ignore missing temperature sensor
    if (axp_read(0x50, &reg_val)) {
        axp_write(0x50, reg_val | (1 << 4)); // Bit 4: 1 = external fixed input, ignores charger
    }

    // POWER RAILS: deliberately NOT switching anything off here. The old code
    // cleared DC2-DC5 and every ALDO/BLDO/DLDO a moment AFTER the BSP had already
    // initialised the AMOLED, which cut the panel's supply and left the screen
    // black even though the firmware kept running. We only make sure the rails
    // this firmware needs are ON at 3.3 V (a no-op when they already are).
    axp_ensure_rail("DCDC1", 0x82, 0x1F, 0x12, 0x80, 0x01);  // 3300 mV system rail: (3300-1500)/100 = 18
    axp_ensure_rail("ALDO1", 0x92, 0x1F, 0x1C, 0x90, 0x01);  // 3300 mV display rail: (3300-500)/100 = 28
    axp_ensure_rail("ALDO3", 0x94, 0x1F, 0x1C, 0x90, 0x04);  // 3300 mV ES8311 audio codec

    // Enable ADCs: General (5), TEMP (4), SYS (3), VBUS (2), BATT (0). Disable TS ADC (1).
    if (axp_read(0x30, &reg_val)) {
        reg_val |= (1 << 5) | (1 << 4) | (1 << 3) | (1 << 2) | (1 << 0);
        reg_val &= ~(1 << 1); 
        axp_write(0x30, reg_val);
    }

    // Disable all IRQs
    axp_write(0x40, 0x00);
    axp_write(0x41, 0x00);
    axp_write(0x42, 0x00);

    // Clear IRQ Status
    axp_write(0x48, 0xFF);
    axp_write(0x49, 0xFF);
    axp_write(0x4A, 0xFF);

    // Enable specific IRQs: BAT_INSERT, BAT_REMOVE, VBUS_INSERT, VBUS_REMOVE, PKEY_SHORT, PKEY_LONG, BAT_CHG_DONE, BAT_CHG_START
    // PKEY_NEGATIVE (bit1) / PKEY_POSITIVE (bit0) = key pressed / released: they give the button task the
    // exact moment of the press, which is needed to detect a 500 ms hold (the PMU's own long-press IRQ is >= 1 s).
    axp_write(0x41, (1 << 5) | (1 << 4) | (1 << 7) | (1 << 6) | (1 << 3) | (1 << 2) | (1 << 1) | (1 << 0));
    axp_write(0x42, (1 << 4) | (1 << 3));

    // Set precharge current to 50mA (Bit 3:0, 25mA steps -> 2 * 25 = 50)
    if (axp_read(0x61, &reg_val)) {
        axp_write(0x61, (reg_val & 0xF0) | 0x02);
    }

    // Set constant charge current to 400mA (Bit 4:0, 10 -> 400mA)
    if (axp_read(0x62, &reg_val)) {
        axp_write(0x62, (reg_val & 0xE0) | 0x0A);
    }

    // Set termination current to 25mA (Bit 3:0, 1 * 25 = 25mA)
    if (axp_read(0x63, &reg_val)) {
        axp_write(0x63, (reg_val & 0xF0) | 0x01);
    }

    // Set charge target voltage to 4.2V (Bits 2:0, 011 = 4.2V)
    if (axp_read(0x64, &reg_val)) {
        axp_write(0x64, (reg_val & 0xF8) | 0x03);
    }

    return true;
}

float axp2101_get_voltage(void) {
    // Read VBAT_H (0x34) and VBAT_L (0x35) in ONE transaction so the two bytes
    // always belong to the same ADC conversion (two separate reads can straddle
    // an update and give a wildly wrong value).
    uint8_t buf[2] = {0};
    if (!axp_read_bytes(0x34, buf, 2)) return 0.0f;

    // AXP2101 VBAT ADC is 14-bit: high 6 bits in 0x34, low 8 bits in 0x35. 1 LSB = 1 mV.
    uint16_t raw = ((buf[0] & 0x3F) << 8) | buf[1];
    return raw / 1000.0f;
}

bool axp2101_is_battery_present(void) {
    uint8_t status = 0;
    // PMU STATUS1 (0x00) bit 3: battery present
    if (axp_read(0x00, &status)) {
        return (status & 0x08) != 0;
    }
    return false;
}

bool axp2101_is_vbus_good(void) {
    uint8_t status = 0;
    // PMU STATUS1 (0x00) bit 5: VBUS good (USB / charger attached).
    // (Bit 4 is the BATFET state, NOT VBUS - the old code checked the wrong bit.)
    return axp_read(0x00, &status) && (status & 0x20);
}

bool axp2101_is_charging(void) {
    uint8_t st1 = 0, st2 = 0;
    if (axp_read(0x00, &st1) && axp_read(0x01, &st2)) {
        bool vbus_good = (st1 & 0x20) != 0;
        // PMU STATUS2 (0x01) bits 7:5 = battery current direction: 001 = charging
        bool charging_active = ((st2 >> 5) & 0x07) == 0x01;
        return vbus_good && charging_active;
    }
    return false;
}

bool axp2101_check_short_press(void) {
    uint8_t irq_status1 = 0;
    uint8_t irq_status2 = 0;
    uint8_t irq_status3 = 0;
    bool pressed = false;

    // AXP2101 groups interrupts into 3 registers. We read & drain them so they don't pile up.
    if (axp_read(0x48, &irq_status1) && irq_status1 != 0) {
        axp_write(0x48, irq_status1);
    }
    
    if (axp_read(0x49, &irq_status2) && irq_status2 != 0) {
        if (irq_status2 & 0x08) { // Bit 3 is Short press
            pressed = true;
        }
        axp_write(0x49, irq_status2);
    }
    
    if (axp_read(0x4A, &irq_status3) && irq_status3 != 0) {
        axp_write(0x4A, irq_status3);
    }

    return pressed;
}

// Power-key events for the button task. Reads only the IRQ register that holds the
// key bits (0x49) and clears the bits it saw; the other two IRQ registers are
// drained occasionally so stale flags never pile up.
// Bit mask of PWR_KEY_EV_* since the last call (0 = nothing happened).
int axp2101_poll_power_key_events(void) {
    static uint8_t drain_div = 0;
    uint8_t st = 0;
    int ev = 0;

    if (axp_read(0x49, &st) && st != 0) {
        if (st & 0x02) ev |= PWR_KEY_EV_DOWN;    // PKEY negative edge: pressed
        if (st & 0x01) ev |= PWR_KEY_EV_UP;      // PKEY positive edge: released
        if (st & 0x08) ev |= PWR_KEY_EV_SHORT;   // PKEY short press (reported on release)
        if (st & 0x04) ev |= PWR_KEY_EV_LONG;    // PKEY long press (PMU threshold, >= 1 s)
        axp_write(0x49, st);
    }
    if (++drain_div >= 50) {
        drain_div = 0;
        uint8_t other = 0;
        if (axp_read(0x48, &other) && other) axp_write(0x48, other);
        if (axp_read(0x4A, &other) && other) axp_write(0x4A, other);
    }
    return ev;
}

// Legacy interface: 0 = none, 1 = short press, 2 = long press.
int axp2101_poll_power_key(void) {
    int ev = axp2101_poll_power_key_events();
    if (ev & PWR_KEY_EV_SHORT) return 1;
    if (ev & PWR_KEY_EV_LONG)  return 2;
    return 0;
}

int axp2101_get_gauge_percentage(void) {
    uint8_t soc = 0;
    if (!axp_read(0xA4, &soc)) return -1;   // AXP2101 fuel-gauge SOC register
    soc &= 0x7F;                            // 7-bit value, 0..100
    return soc > 100 ? 100 : soc;
}

uint8_t axp2101_get_internal_percentage(void) {
    int g = axp2101_get_gauge_percentage();
    return g < 0 ? 0 : (uint8_t)g;
}

// ---------------------------------------------------------------------------
// Voltage -> percentage (resting single-cell Li-ion/LiPo, 4.20 V full).
// Used to sanity-check the fuel gauge and as a fallback if it misbehaves.
// ---------------------------------------------------------------------------
static const struct { float v; uint8_t pct; } lipo_curve[] = {
    {4.20f, 100}, {4.15f, 95}, {4.11f, 90}, {4.08f, 85}, {4.02f, 80},
    {3.98f,  75}, {3.95f, 70}, {3.91f, 65}, {3.87f, 60}, {3.85f, 55},
    {3.84f,  50}, {3.82f, 45}, {3.80f, 40}, {3.79f, 35}, {3.77f, 30},
    {3.75f,  25}, {3.73f, 20}, {3.71f, 15}, {3.69f, 10}, {3.61f,  5},
    {3.27f,   0},
};
#define CURVE_LEN (sizeof(lipo_curve) / sizeof(lipo_curve[0]))

int battery_voltage_to_percent(float v) {
    if (v >= lipo_curve[0].v) return 100;
    if (v <= lipo_curve[CURVE_LEN - 1].v) return 0;
    for (size_t i = 1; i < CURVE_LEN; i++) {
        if (v >= lipo_curve[i].v) {
            float span_v = lipo_curve[i - 1].v - lipo_curve[i].v;
            float span_p = (float)(lipo_curve[i - 1].pct - lipo_curve[i].pct);
            float frac = (v - lipo_curve[i].v) / span_v;
            return (int)(lipo_curve[i].pct + frac * span_p + 0.5f);
        }
    }
    return 0;
}

// Median of 5 quick voltage reads - rejects the odd bad I2C sample / ADC glitch.
static float read_voltage_median(void) {
    float s[5];
    for (int i = 0; i < 5; i++) s[i] = axp2101_get_voltage();
    for (int i = 1; i < 5; i++) {
        float k = s[i]; int j = i - 1;
        while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
        s[j + 1] = k;
    }
    return s[2];
}

bool battery_poll(battery_tracker_t *tracker, battery_status_t *out) {
    memset(out, 0, sizeof(*out));
    out->percent = -1;

    uint8_t st1 = 0, st2 = 0;
    if (!axp_read(0x00, &st1) || !axp_read(0x01, &st2)) {
        ESP_LOGW(TAG, "PMU not responding");
        return false;                       // caller keeps showing the last good value
    }

    out->present     = (st1 & 0x08) != 0;
    out->vbus_good   = (st1 & 0x20) != 0;
    out->charging    = out->vbus_good && (((st2 >> 5) & 0x07) == 0x01);
    out->charge_done = out->vbus_good && ((st2 & 0x07) == 0x04);

    if (!out->present) {
        tracker->is_initialized = false;    // re-seed filter when a battery returns
        return true;                        // valid answer: "no battery"
    }

    float raw_v = read_voltage_median();
    if (raw_v < 2.0f) {
        ESP_LOGW(TAG, "Battery present but ADC read %.3fV - ignoring sample", raw_v);
        return false;
    }

    // Smooth voltage with an EMA, but re-seed on big steps (USB plugged/unplugged).
    if (!tracker->is_initialized || fabsf(raw_v - tracker->filtered_voltage) > 0.15f) {
        tracker->filtered_voltage = raw_v;
        tracker->is_initialized = true;
    } else {
        tracker->filtered_voltage = tracker->alpha * raw_v +
                                    (1.0f - tracker->alpha) * tracker->filtered_voltage;
    }
    out->voltage = tracker->filtered_voltage;

    // Voltage-based estimate. While charging the terminal voltage reads high
    // (charge current x internal resistance), so take a little off.
    float v_curve = tracker->filtered_voltage;
    if (out->charging) v_curve -= 0.05f;
    int soc_volt  = battery_voltage_to_percent(v_curve);
    int soc_gauge = axp2101_get_gauge_percentage();

    // Trust the AXP2101 coulomb-counter gauge when it agrees with the voltage
    // estimate; if it is wildly off (uncalibrated / just reset / stuck) fall
    // back to the voltage curve.
    int pct = soc_volt;
    bool used_gauge = false;
    if (soc_gauge >= 0 && abs(soc_gauge - soc_volt) <= 25) {
        pct = soc_gauge;
        used_gauge = true;
    }
    if (out->charge_done) pct = 100;        // charger finished: battery is full
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    out->percent = pct;

    ESP_LOGI(TAG, "V: %.3f (raw %.3f) | gauge: %d%% | curve: %d%% | shown: %d%% (%s) | VBUS: %s | chg: %s%s",
             out->voltage, raw_v, soc_gauge, soc_volt, pct, used_gauge ? "gauge" : "voltage",
             out->vbus_good ? "yes" : "no", out->charging ? "yes" : "no",
             out->charge_done ? " (done)" : "");
    return true;
}

// Legacy wrapper kept for API compatibility.
void battery_update(battery_tracker_t *tracker, float *out_voltage, float *out_percentage) {
    battery_status_t st;
    if (battery_poll(tracker, &st) && st.present && st.percent >= 0) {
        *out_voltage = st.voltage;
        *out_percentage = (float)st.percent;
    } else {
        *out_voltage = 0.0f;
        *out_percentage = 0.0f;
    }
}
