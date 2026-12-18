// File: Smartwatch_OS/main/battery.c
#include "battery.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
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

static SemaphoreHandle_t s_mx = NULL;     // serialises battery_poll() between the UI timer, the charging arc and the phone link

bool axp2101_init_pmu(i2c_master_bus_handle_t bus) {
    if (!s_mx) s_mx = xSemaphoreCreateMutex();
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

// Software power-off: AXP2101 COMMON_CONFIG (0x10) bit 0 = soft power off (same as XPowersLib shutdown()).
bool axp2101_power_off(void) {
    uint8_t v = 0;
    if (!axp_read(0x10, &v)) return false;
    return axp_write(0x10, (uint8_t)(v | 0x01));
}

bool axp2101_read_regs(uint8_t reg, uint8_t *buf, size_t len) {
    return axp_read_bytes(reg, buf, len);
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

// ---------------------------------------------------------------------------
// ONE battery percentage for the whole watch.
//
// Before, the top-right icon, the charging arc and the phone status each computed their own number (voltage
// curve, raw fuel gauge, raw fuel gauge), and the icon switched between "gauge" and "voltage" whenever the two
// drifted 25 points apart or the charger changed state, so the number jumped when the cable was plugged in or
// out. Now:
//   1. The voltage is corrected for the voltage the charger adds on top of the battery (constant-current phase)
//      BEFORE it is filtered, so plugging / unplugging does not step the estimate.
//   2. The AXP2101 fuel gauge is only believed after it agreed with the voltage for a few polls in a row
//      (hysteresis, so it cannot flip back and forth); an uncalibrated gauge is simply ignored.
//   3. The number that is shown follows the estimate by at most one point per few seconds, and only in the
//      direction that makes sense: charging never lowers it, running on battery does not raise it again
//      (a sagging / recovering load must not make it wobble). The constant-voltage phase, where voltage tells
//      nothing, creeps up slowly until the charger reports "done" (then 100).
// ---------------------------------------------------------------------------
#define STEP_NORMAL_US      (10LL * 1000000LL)   // 1 point per 10 s
#define STEP_FAST_US        ( 3LL * 1000000LL)   // 1 point per 3 s while the shown value is far off
#define STEP_CV_US          (90LL * 1000000LL)   // 1 point per 90 s in the charger's constant-voltage phase
#define FAR_OFF_POINTS      15
#define RECOVER_POINTS      10                   // on battery: an under-read this big is repaired at the normal pace
#define RECOVER_SMALL       3                    // on battery: an under-read this big is repaired very slowly (after a load sag)
#define STEP_RECOVER_US     (60LL * 1000000LL)   // 1 point per 60 s
#define CHG_IR_CC_V         0.08f                // volts the charger adds at the 400 mA constant-current phase
#define CHG_IR_PRE_V        0.02f                // ... in trickle / pre-charge (50 mA)
#define GAUGE_TRUST_DIFF    8                    // gauge within this many points of the voltage estimate ...
#define GAUGE_TRUST_POLLS   3                    // ... this many polls in a row -> trusted
#define GAUGE_DISTRUST_DIFF 20                   // trusted gauge further off than this -> ignored again
#define GAUGE_MAX_OPTIMISM  10                   // on battery the gauge may read at most this many points above the voltage curve
#define SHOWN_STALE_US      (8LL * 1000000LL)

static struct {
    bool    have;            // `shown` holds a value
    int     shown;           // what every screen displays
    int64_t last_step_us;    // when `shown` last moved
    bool    veff_init;
    float   veff;            // filtered, charger-corrected voltage
    float   vraw;            // filtered raw voltage (for the log / out->voltage)
    int     gauge_good;      // consecutive polls with gauge ~ voltage
    bool    gauge_trusted;
    int64_t last_poll_us;    // previous poll (the filter and the pacing work in elapsed time, not in poll counts)
} s_bs;
static volatile int     s_pub_pct = -1;
static volatile int64_t s_pub_us  = 0;

static bool battery_poll_locked(battery_tracker_t *tracker, battery_status_t *out) {
    memset(out, 0, sizeof(*out));
    out->percent = -1;

    uint8_t st1 = 0, st2 = 0;
    if (!axp_read(0x00, &st1) || !axp_read(0x01, &st2)) {
        ESP_LOGW(TAG, "PMU not responding");
        return false;                       // caller keeps showing the last good value
    }

    const int64_t now = esp_timer_get_time();
    const int phase = st2 & 0x07;           // 0 trickle, 1 pre-charge, 2 constant current, 3 constant voltage, 4 done, 5 not charging
    out->present     = (st1 & 0x08) != 0;
    out->vbus_good   = (st1 & 0x20) != 0;
    out->charging    = out->vbus_good && (((st2 >> 5) & 0x07) == 0x01);
    out->charge_done = out->vbus_good && phase == 4;
    const bool cv    = out->vbus_good && phase == 3;

    if (!out->present) {
        memset(&s_bs, 0, sizeof(s_bs));     // re-seed everything when a battery returns
        if (tracker) tracker->is_initialized = false;
        s_pub_pct = -1;
        s_pub_us = now;
        return true;                        // valid answer: "no battery"
    }

    float raw_v = read_voltage_median();
    if (raw_v < 2.0f) {
        ESP_LOGW(TAG, "Battery present but ADC read %.3fV - ignoring sample", raw_v);
        return false;
    }

    // 1) charger-corrected voltage, then smoothing (re-seed only on a really big step)
    float comp = 0.0f;
    if (out->charging && !out->charge_done) {
        if (phase == 2)                    comp = CHG_IR_CC_V;
        else if (phase == 0 || phase == 1) comp = CHG_IR_PRE_V;
    }
    float v_eff = raw_v - comp;
    // `alpha` is the weight of one poll at the nominal 2 s poll rate. With the screen off nobody polls that often (the
    // phone status and the battery test ask once a minute), and a fixed per-poll weight then meant a filter time
    // constant of 20 minutes: the number lagged the real voltage by tens of percent. Scale it with the time that passed.
    float alpha = (tracker && tracker->alpha > 0.0f && tracker->alpha <= 1.0f) ? tracker->alpha : 0.05f;
    if (s_bs.last_poll_us > 0 && now > s_bs.last_poll_us && alpha < 0.999f) {
        float dt  = (float)(now - s_bs.last_poll_us) / 1e6f;
        float tau = -2.0f / logf(1.0f - alpha);                  // seconds
        alpha = 1.0f - expf(-dt / tau);
        if (alpha < 0.01f) alpha = 0.01f;
    }
    s_bs.last_poll_us = now;
    if (!s_bs.veff_init || fabsf(v_eff - s_bs.veff) > 0.15f) {
        s_bs.veff = v_eff;
        s_bs.vraw = raw_v;
        s_bs.veff_init = true;
    } else {
        s_bs.veff = alpha * v_eff + (1.0f - alpha) * s_bs.veff;
        s_bs.vraw = alpha * raw_v + (1.0f - alpha) * s_bs.vraw;
    }
    out->voltage = s_bs.vraw;
    if (tracker) { tracker->filtered_voltage = s_bs.vraw; tracker->is_initialized = true; }

    // 2) gauge with hysteresis
    int soc_volt  = battery_voltage_to_percent(s_bs.veff);
    int soc_gauge = axp2101_get_gauge_percentage();
    if (soc_gauge >= 0) {
        int d = abs(soc_gauge - soc_volt);
        if (d <= GAUGE_TRUST_DIFF) {
            if (s_bs.gauge_good < GAUGE_TRUST_POLLS) s_bs.gauge_good++;
            if (s_bs.gauge_good >= GAUGE_TRUST_POLLS) s_bs.gauge_trusted = true;
        } else if (d > GAUGE_DISTRUST_DIFF) {
            s_bs.gauge_good = 0;
            s_bs.gauge_trusted = false;
        }
    }
    const bool use_gauge = s_bs.gauge_trusted && soc_gauge >= 0;
    int est = use_gauge ? soc_gauge : soc_volt;
    // The AXP2101 gauge in this watch runs optimistic (battery test: 58 % on the gauge while the voltage said 18 %), and
    // the old 20-point distrust limit let it lead the display for two hours before the voltage forced a 50-point fall.
    // On battery the gauge may now be at most GAUGE_MAX_OPTIMISM points above the voltage curve.
    if (use_gauge && !out->vbus_good && est > soc_volt + GAUGE_MAX_OPTIMISM) est = soc_volt + GAUGE_MAX_OPTIMISM;

    // 3) target and slow, one-directional movement of the shown value
    const bool pushing = out->charging || cv;                     // the charger is actively filling the cell
    int target = est;
    if (out->charge_done)      target = 100;
    else if (pushing && target > 99) target = 99;
    if (cv && !use_gauge)      target = 99;                       // voltage is flat at 4.2 V here: creep towards "almost full"
    if (target < 0) target = 0;
    if (target > 100) target = 100;

    if (!s_bs.have) {
        int seed = target;
        if (cv && !use_gauge) seed = 90;                          // constant-voltage phase starts at roughly 85-90 %
        s_bs.shown = seed;
        s_bs.have = true;
        s_bs.last_step_us = now;
    } else if (out->charge_done) {
        s_bs.shown = 100;                                         // the charger says full
    } else {
        int diff = target - s_bs.shown;
        if (diff != 0) {
            bool allowed;
            if (pushing)                allowed = diff > 0;                              // charging never lowers it
            else if (!out->vbus_good)   allowed = diff < 0 || diff >= RECOVER_SMALL;     // on battery: down (or repair an under-read)
            else                        allowed = abs(diff) > FAR_OFF_POINTS;            // plugged in, charger idle / settling: hold
            if (allowed) {
                int64_t iv = (abs(diff) > FAR_OFF_POINTS) ? STEP_FAST_US
                           : (cv && !use_gauge)           ? STEP_CV_US
                           : (!out->vbus_good && diff > 0 && diff < RECOVER_POINTS) ? STEP_RECOVER_US
                                                          : STEP_NORMAL_US;
                // Steps are paced by elapsed time, not by poll count: a poll after a minute of screen-off covers six
                // 10 s steps instead of one (the shown value used to fall at most 1 point per poll = 1 per minute).
                int64_t elapsed = now - s_bs.last_step_us;
                if (elapsed >= iv) {
                    int steps = (int)(elapsed / iv);
                    if (steps > abs(diff)) steps = abs(diff);
                    s_bs.shown += (diff > 0) ? steps : -steps;
                    s_bs.last_step_us = (steps == abs(diff)) ? now : s_bs.last_step_us + (int64_t)steps * iv;
                }
            } else {
                s_bs.last_step_us = now;                              // nothing may move: pacing starts when a change is allowed
            }
        } else {
            s_bs.last_step_us = now;                                  // already on target: pacing starts when it changes
        }
    }
    out->percent = s_bs.shown;
    s_pub_pct = s_bs.shown;
    s_pub_us = now;

    ESP_LOGI(TAG, "V: %.3f (eff %.3f) | gauge: %d%%%s | curve: %d%% | target: %d%% | shown: %d%% | VBUS: %s | phase: %d%s",
             s_bs.vraw, s_bs.veff, soc_gauge, use_gauge ? " (trusted)" : " (ignored)", soc_volt, target, s_bs.shown,
             out->vbus_good ? "yes" : "no", phase, out->charging ? " chg" : "");
    return true;
}

bool battery_poll(battery_tracker_t *tracker, battery_status_t *out) {
    if (s_mx && xSemaphoreTake(s_mx, pdMS_TO_TICKS(300)) != pdTRUE) {
        memset(out, 0, sizeof(*out));
        out->percent = -1;
        return false;
    }
    bool ok = battery_poll_locked(tracker, out);
    if (s_mx) xSemaphoreGive(s_mx);
    return ok;
}

int battery_percent_shown(void) {
    int64_t now = esp_timer_get_time();
    if (s_pub_us == 0 || now - s_pub_us > SHOWN_STALE_US) {
        battery_status_t tmp;
        battery_poll(NULL, &tmp);
    }
    return s_pub_pct;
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
