// File: Smartwatch_OS/main/app_car.c
//
// Car remote over ESP-NOW: FORWARD / BACKWARD / LEFT / RIGHT / STOP touch buttons, speed slider, a
// lights on/off toggle and a GYRO toggle. The state is sent 20 times a second, so the receiver can stop
// the car on its own when the packets stop (watch out of range, app closed, battery dead).
//
//   HOLD  mode (default): the car moves only while a button is held; letting go stops it.
//   LATCH mode: FORWARD / BACKWARD keep driving, LEFT / RIGHT steer (tap again to centre), STOP stops.
//   GYRO  mode: the watch's QMI8658 IMU drives the car. Tilt the watch forward / back (pitch) to drive
//               forward / backward, and roll the wrist to steer.
//               * Switching GYRO on starts a ~1 s gyro calibration (hold the watch still); the pose you
//                 are holding when it ends becomes the neutral "car stopped" pose.
//               * ZERO re-centres the neutral pose at any time (needed now and then for yaw, which drifts).
//               * AXIS picks what steers: ROLL, PITCH (then roll drives forward / back) or YAW.
//               * STOP, Back, an IMU read failure, or switching GYRO off all stop the car immediately.
//               * Flip an axis with roll_sign / pitch_sign / yaw_sign = -1 in /sdcard/robot.cfg.
//               * INVERT flips the direction of both gyro axes (tilt forward = reverse, roll left = steer right).
//                 It is remembered (NVS) across app opens and reboots.
//               The touch direction buttons are ignored while GYRO is on (STOP still works, and also
//               switches GYRO off). Speed slider = the speed at full tilt.
#include "apps_hub.h"
#include "robot_link.h"
#include "qmi8658.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "APP_CAR";

#define RAD2DEG 57.29578f

// ---- gyro tuning (degrees) ----
#define GYRO_CALIB_SAMPLES   40      // ~1 s at 25 ms per loop
#define GYRO_PITCH_DEAD      10.0f   // no drive inside +-10 deg of the neutral pose
#define GYRO_PITCH_FULL      40.0f   // full speed at +-40 deg
#define GYRO_STEER_DEAD      10.0f
#define GYRO_STEER_FULL      45.0f
#define GYRO_MAX_READ_FAILS  8       // consecutive I2C read failures before the car is stopped

enum { D_NONE = 0, D_FWD, D_BACK, D_LEFT, D_RIGHT, D_STOP };
enum { G_OFF = 0, G_CALIB = 1, G_RUN = 2, G_MISSING = 3 };

static volatile int8_t  s_thr = 0, s_steer = 0;
static volatile uint8_t s_lights = 0;
static volatile uint8_t s_cmd = 0;
static uint8_t s_speed = 70;
static bool s_latch = false;

static volatile bool    s_gyro_on = false;     // user wants gyro control
static volatile bool    s_zero_req = false;    // ZERO pressed
static volatile bool    s_invert = false;      // INVERT: flip both gyro axes
static volatile uint8_t s_gyro_axis = 0;       // what steers: 0 roll, 1 pitch, 2 yaw (kept until reboot)
static const char *AXIS_NAMES[3] = { "ROLL", "PITCH", "YAW" };
static volatile int     s_gyro_state = G_OFF;
static volatile int8_t  s_g_pitch = 0, s_g_steer = 0;   // neutral-relative angles, for the readout

static volatile bool s_run = false;
static TaskHandle_t s_task = NULL;
static lv_timer_t *s_timer = NULL;
static lv_obj_t *s_lights_btn, *s_lights_lbl, *s_mode_lbl, *s_speed_lbl;
static lv_obj_t *s_gyro_btn, *s_gyro_lbl, *s_read_lbl, *s_inv_btn, *s_inv_lbl, *s_axis_lbl;
static bool s_link_ok = false;

#define CAR_NVS_NS   "smartwatch"
#define CAR_NVS_INV  "car_inv"

static void invert_load(void) {
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(CAR_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, CAR_NVS_INV, &v);
        nvs_close(h);
    }
    s_invert = (v != 0);
}

static void invert_save(void) {
    nvs_handle_t h;
    if (nvs_open(CAR_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, CAR_NVS_INV, s_invert ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void update_cmd(void) {
    if (s_thr > 0) s_cmd = 1;
    else if (s_thr < 0) s_cmd = 2;
    else if (s_steer < 0) s_cmd = 3;
    else if (s_steer > 0) s_cmd = 4;
    else s_cmd = 0;
}

static void stop_all(void) { s_thr = 0; s_steer = 0; update_cmd(); }

static void press(int dir) {
    int sp = s_speed;
    if (dir == D_STOP) { stop_all(); return; }
    if (!s_latch) {                                   // HOLD: the pressed button is the whole command
        int tt = robot_cfg()->turn_throttle * sp / 100;
        s_thr = 0; s_steer = 0;
        switch (dir) {
            case D_FWD:   s_thr = (int8_t)sp; break;
            case D_BACK:  s_thr = (int8_t)-sp; break;
            case D_LEFT:  s_steer = (int8_t)-sp; s_thr = (int8_t)tt; break;
            case D_RIGHT: s_steer = (int8_t)sp;  s_thr = (int8_t)tt; break;
        }
    } else {                                          // LATCH: throttle and steering are separate latches
        switch (dir) {
            case D_FWD:   s_thr = (int8_t)sp; break;
            case D_BACK:  s_thr = (int8_t)-sp; break;
            case D_LEFT:  s_steer = (s_steer < 0) ? 0 : (int8_t)-sp; break;
            case D_RIGHT: s_steer = (s_steer > 0) ? 0 : (int8_t)sp; break;
        }
    }
    update_cmd();
}

static void release(int dir) {
    if (s_latch || dir == D_STOP) return;
    stop_all();
}

static void dir_cb(lv_event_t *e) {
    lv_event_code_t c = lv_event_get_code(e);
    int dir = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_gyro_on) {                                  // gyro owns the car: only STOP is accepted, and it ends gyro mode
        if (dir == D_STOP && c == LV_EVENT_PRESSED) { s_gyro_on = false; stop_all(); }
        return;
    }
    if (c == LV_EVENT_PRESSED) press(dir);
    else if (c == LV_EVENT_RELEASED || c == LV_EVENT_PRESS_LOST) release(dir);
}

static void lights_cb(lv_event_t *e) {
    (void)e;
    s_lights = s_lights ? 0 : 1;
    lv_obj_set_style_bg_color(s_lights_btn, s_lights ? lv_color_hex(0xF59E0B) : lv_color_hex(0x2A3342), 0);
    lv_obj_set_style_text_color(s_lights_lbl, s_lights ? lv_color_black() : lv_color_white(), 0);
    lv_label_set_text(s_lights_lbl, s_lights ? LV_SYMBOL_EYE_OPEN "  LIGHTS ON" : LV_SYMBOL_EYE_CLOSE "  LIGHTS OFF");
}

static void mode_cb(lv_event_t *e) {
    (void)e;
    if (s_gyro_on) return;                            // HOLD / LATCH only matter for the touch buttons
    s_latch = !s_latch;
    stop_all();
    lv_label_set_text(s_mode_lbl, s_latch ? "MODE: LATCH" : "MODE: HOLD");
}

static void speed_cb(lv_event_t *e) {
    lv_obj_t *sl = lv_event_get_target(e);
    s_speed = (uint8_t)lv_slider_get_value(sl);
    lv_label_set_text_fmt(s_speed_lbl, "SPEED  %d%%", s_speed);
    if (s_gyro_on) return;                            // the gyro recomputes throttle / steer from s_speed every loop
    // keep a latched drive in step with the new speed
    if (s_thr > 0) s_thr = (int8_t)s_speed; else if (s_thr < 0) s_thr = (int8_t)-s_speed;
    if (s_steer > 0) s_steer = (int8_t)s_speed; else if (s_steer < 0) s_steer = (int8_t)-s_speed;
}

static void gyro_cb(lv_event_t *e) {
    (void)e;
    bool on = !s_gyro_on;
    stop_all();
    s_zero_req = false;
    if (on) s_gyro_state = G_CALIB;                   // the task confirms / corrects this once the IMU is up
    s_gyro_on = on;
}

static void zero_cb(lv_event_t *e) {
    (void)e;
    if (s_gyro_on) s_zero_req = true;
}

static void invert_cb(lv_event_t *e) {
    (void)e;
    s_invert = !s_invert;
    invert_save();
    if (s_gyro_on) { stop_all(); s_zero_req = true; }   // flipped direction: re-centre so the car does not lurch
}

static void axis_cb(lv_event_t *e) {
    (void)e;
    s_gyro_axis = (uint8_t)((s_gyro_axis + 1) % 3);
    lv_label_set_text(s_axis_lbl, AXIS_NAMES[s_gyro_axis]);
    if (s_gyro_on) { stop_all(); s_zero_req = true; } // new axis: re-centre so the car does not lurch
}

static int8_t clamp_deg(float v) {
    if (v > 90.f) v = 90.f;
    if (v < -90.f) v = -90.f;
    return (int8_t)lrintf(v);
}

// angle (deg, signed) -> signed percent of the current speed, with a dead zone around neutral
static int axis_to_pct(float deg, float dead, float full, int speed) {
    float a = fabsf(deg);
    if (a <= dead) return 0;
    if (a > full) a = full;
    int v = (int)lrintf((a - dead) / (full - dead) * (float)speed);
    return deg < 0.f ? -v : v;
}

static void car_task(void *arg) {
    (void)arg;
    uint8_t seq = 0;
    unsigned tick = 0;
    bool imu_ready = false, zero_pending = false, first = true;
    int calib_left = 0, fails = 0;
    float gbias[3] = {0, 0, 0};
    float roll = 0, pitch = 0, yaw = 0, roll0 = 0, pitch0 = 0, yaw0 = 0;
    int64_t last_us = esp_timer_get_time();
    const robot_cfg_t *cfg = robot_cfg();

    while (s_run) {
        bool want = s_gyro_on;
        if (want && !imu_ready) {
            imu_ready = qmi8658_init();
            if (imu_ready) {
                calib_left = GYRO_CALIB_SAMPLES;
                gbias[0] = gbias[1] = gbias[2] = 0;
                first = true; zero_pending = false; fails = 0;
                s_gyro_state = G_CALIB;
                stop_all();
            } else {
                ESP_LOGE(TAG, "QMI8658 not found");
                s_gyro_on = false;
                s_gyro_state = G_MISSING;
                want = false;
            }
        } else if (!want && imu_ready) {
            qmi8658_deinit();
            imu_ready = false;
            stop_all();
            if (s_gyro_state != G_MISSING) s_gyro_state = G_OFF;
        } else if (!want && !imu_ready && s_gyro_state == G_CALIB) {
            s_gyro_state = G_OFF;                     // switched off again before the IMU came up
        }

        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_us) / 1e6f;
        last_us = now_us;
        if (dt <= 0.f || dt > 0.2f) dt = 0.025f;

        if (imu_ready) {
            float a[3], g[3];
            if (qmi8658_read(a, g)) {
                fails = 0;
                if (calib_left > 0) {
                    for (int i = 0; i < 3; i++) gbias[i] += g[i] / (float)GYRO_CALIB_SAMPLES;
                    stop_all();
                    if (--calib_left == 0) { s_gyro_state = G_RUN; zero_pending = true; }
                } else {
                    for (int i = 0; i < 3; i++) g[i] -= gbias[i];
                    float roll_acc  = atan2f(a[1], a[2]) * RAD2DEG;
                    float pitch_acc = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD2DEG;
                    if (first) { roll = roll_acc; pitch = pitch_acc; yaw = 0; first = false; }
                    else {
                        roll  = 0.97f * (roll  + g[0] * dt) + 0.03f * roll_acc;
                        pitch = 0.97f * (pitch + g[1] * dt) + 0.03f * pitch_acc;
                        if (fabsf(g[2]) > 0.6f) yaw += g[2] * dt;          // dead band against noise
                    }
                    if (s_zero_req || zero_pending) {
                        roll0 = roll; pitch0 = pitch; yaw0 = yaw;
                        s_zero_req = false; zero_pending = false;
                    }
                    float inv = s_invert ? -1.0f : 1.0f;                // INVERT button: flip both axes
                    float r  = (roll  - roll0)  * cfg->roll_sign * inv;
                    float pt = (pitch - pitch0) * cfg->pitch_sign * inv;
                    float yw = (yaw   - yaw0)   * cfg->yaw_sign * inv;
                    uint8_t ax = s_gyro_axis;                       // AXIS button: what steers
                    float p  = (ax == 1) ? r : pt;                  // PITCH steers -> roll drives
                    float st = (ax == 0) ? r : (ax == 1 ? pt : yw);
                    s_g_pitch = clamp_deg(p);
                    s_g_steer = clamp_deg(st);
                    int sp = s_speed;
                    s_thr   = (int8_t)axis_to_pct(p,  GYRO_PITCH_DEAD, GYRO_PITCH_FULL, sp);
                    s_steer = (int8_t)axis_to_pct(st, GYRO_STEER_DEAD, GYRO_STEER_FULL, sp);
                    update_cmd();
                }
            } else {
                stop_all();                                               // no valid reading: never keep driving
                if (++fails >= GYRO_MAX_READ_FAILS) {
                    ESP_LOGE(TAG, "IMU read failed %d times: gyro control off", fails);
                    s_gyro_on = false;
                    s_gyro_state = G_MISSING;
                }
            }
        } else {
            s_zero_req = false;
            s_g_pitch = s_g_steer = 0;
        }

        if ((tick++ & 1) == 0) {                                          // every 2nd loop: 20 packets/s
            car_packet_t p = { .magic = { 'W', 'C' }, .seq = seq++, .throttle = s_thr, .steer = s_steer,
                               .lights = s_lights, .cmd = s_cmd, .speed = s_speed };
            robot_link_send(&p, sizeof(p));
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    if (imu_ready) qmi8658_deinit();
    s_gyro_state = G_OFF;
    for (int i = 0; i < 4; i++) {                    // last words: STOP (a few times, radio is lossy)
        car_packet_t p = { .magic = { 'W', 'C' }, .seq = seq++, .throttle = 0, .steer = 0,
                           .lights = s_lights, .cmd = 0, .speed = s_speed };
        robot_link_send(&p, sizeof(p));
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    s_task = NULL;
    vTaskDelete(NULL);
}

static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    bool on = s_gyro_on;
    lv_label_set_text(s_gyro_lbl, on ? "GYRO ON" : "GYRO OFF");
    lv_obj_set_style_bg_color(s_gyro_btn, on ? lv_color_hex(0x2E7D32) : lv_color_hex(0x2A3342), 0);
    bool inv = s_invert;
    lv_label_set_text(s_inv_lbl, inv ? "INV ON" : "INV OFF");
    lv_obj_set_style_bg_color(s_inv_btn, inv ? lv_color_hex(0xEF6C00) : lv_color_hex(0x2A3342), 0);

    const char *axis = AXIS_NAMES[s_gyro_axis];
    const char *drive = (s_gyro_axis == 1) ? "ROLL" : "PITCH";
    if (!s_link_ok) { lv_label_set_text(s_read_lbl, "RADIO ERROR"); return; }
    switch (s_gyro_state) {
        case G_CALIB:   lv_label_set_text(s_read_lbl, "Hold still... calibrating"); break;
        case G_RUN:     lv_label_set_text_fmt(s_read_lbl, "Drive %s %+d  Steer %s %+d", drive, s_g_pitch, axis, s_g_steer); break;
        case G_MISSING: lv_label_set_text(s_read_lbl, "IMU (QMI8658) not found"); break;
        default:        lv_label_set_text_fmt(s_read_lbl, "Steer by %s", axis); break;
    }
}

static void on_close(void) {
    s_gyro_on = false;
    stop_all();
    s_run = false;
    for (int i = 0; i < 40 && s_task != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));
    robot_link_close();
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
}

static lv_obj_t *dpad_btn(lv_obj_t *root, int x, int y, const char *symbol, const char *text, int dir, uint32_t col) {
    lv_obj_t *b = lv_button_create(root);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_size(b, 120, 78);
    lv_obj_set_style_radius(b, 22, 0);
    lv_obj_set_style_bg_color(b, lv_color_hex(col), 0);
    lv_obj_set_style_bg_color(b, lv_color_hex(0x5B6B85), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(b, 2, 0);
    lv_obj_set_style_border_color(b, lv_color_hex(0x3B465A), 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_t *s = lv_label_create(b);
    lv_label_set_text(s, symbol);
    lv_obj_set_style_text_font(s, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(s, lv_color_white(), 0);
    lv_obj_align(s, LV_ALIGN_CENTER, 0, -12);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_align(l, LV_ALIGN_CENTER, 0, 20);
    lv_obj_add_event_cb(b, dir_cb, LV_EVENT_ALL, (void *)(intptr_t)dir);
    return b;
}

void apps_open_car(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("", lv_color_hex(0x4FC3F7), on_close, true);
    if (!root) return;

    s_link_ok = (robot_link_open(ROBOT_CAR) == ESP_OK);
    if (!s_link_ok) ESP_LOGE(TAG, "ESP-NOW could not start");
    s_speed = robot_cfg()->speed;
    s_latch = false;
    s_lights = 0;
    s_gyro_on = false; s_zero_req = false; s_gyro_state = G_OFF;
    invert_load();
    s_g_pitch = s_g_steer = 0;
    stop_all();

    const uint32_t k = 0x222B3A;
    dpad_btn(root, 145,  62, LV_SYMBOL_UP,    "FORWARD",  D_FWD,   k);
    dpad_btn(root,  15, 144, LV_SYMBOL_LEFT,  "LEFT",     D_LEFT,  k);
    dpad_btn(root, 145, 144, LV_SYMBOL_STOP,  "STOP",     D_STOP,  0x4B5563);
    dpad_btn(root, 275, 144, LV_SYMBOL_RIGHT, "RIGHT",    D_RIGHT, k);
    dpad_btn(root, 145, 226, LV_SYMBOL_DOWN,  "BACKWARD", D_BACK,  k);

    s_speed_lbl = lv_label_create(root);
    lv_label_set_text_fmt(s_speed_lbl, "SPEED  %d%%", s_speed);
    lv_obj_set_style_text_font(s_speed_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_speed_lbl, lv_color_hex(0x9AA5B8), 0);
    lv_obj_set_pos(s_speed_lbl, 20, 312);

    // gyro readout
    s_read_lbl = lv_label_create(root);
    lv_label_set_text(s_read_lbl, "Steer by ROLL");
    lv_obj_set_style_text_font(s_read_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_read_lbl, lv_color_hex(0x7DD3FC), 0);
    lv_obj_set_width(s_read_lbl, 240);
    lv_obj_set_style_text_align(s_read_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_pos(s_read_lbl, 150, 312);

    lv_obj_t *sl = lv_slider_create(root);
    lv_obj_set_pos(sl, 24, 342);
    lv_obj_set_size(sl, 362, 18);
    lv_slider_set_range(sl, 20, 100);
    lv_slider_set_value(sl, s_speed, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(sl, lv_color_hex(0x2A3342), LV_PART_MAIN);
    lv_obj_set_style_bg_color(sl, lv_color_hex(0x4FC3F7), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(sl, lv_color_white(), LV_PART_KNOB);
    lv_obj_set_style_pad_all(sl, 6, LV_PART_KNOB);
    lv_obj_add_event_cb(sl, speed_cb, LV_EVENT_VALUE_CHANGED, NULL);

    s_lights_btn = apps_button(root, 15, 374, 200, 56, lv_color_hex(0x2A3342), "", &lv_font_montserrat_20);
    s_lights_lbl = lv_obj_get_child(s_lights_btn, 0);
    lv_label_set_text(s_lights_lbl, LV_SYMBOL_EYE_CLOSE "  LIGHTS OFF");
    lv_obj_add_event_cb(s_lights_btn, lights_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *mb = apps_button(root, 225, 374, 170, 56, lv_color_hex(0x2A3342), "", &lv_font_montserrat_14);
    s_mode_lbl = lv_obj_get_child(mb, 0);
    lv_label_set_text(s_mode_lbl, "MODE: HOLD");
    lv_obj_add_event_cb(mb, mode_cb, LV_EVENT_CLICKED, NULL);

    s_gyro_btn = apps_button(root, 15, 438, 90, 56, lv_color_hex(0x2A3342), "GYRO OFF", &lv_font_montserrat_14);
    s_gyro_lbl = lv_obj_get_child(s_gyro_btn, 0);
    lv_obj_add_event_cb(s_gyro_btn, gyro_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *ab = apps_button(root, 111, 438, 84, 56, lv_color_hex(0x2A3342), AXIS_NAMES[s_gyro_axis], &lv_font_montserrat_14);
    s_axis_lbl = lv_obj_get_child(ab, 0);
    lv_obj_add_event_cb(ab, axis_cb, LV_EVENT_CLICKED, NULL);

    s_inv_btn = apps_button(root, 201, 438, 98, 56, lv_color_hex(0x2A3342), "INV OFF", &lv_font_montserrat_14);
    s_inv_lbl = lv_obj_get_child(s_inv_btn, 0);
    lv_obj_add_event_cb(s_inv_btn, invert_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *zb = apps_button(root, 305, 438, 90, 56, lv_color_hex(0x2A3342), "ZERO", &lv_font_montserrat_14);
    lv_obj_add_event_cb(zb, zero_cb, LV_EVENT_CLICKED, NULL);

    s_run = s_link_ok;
    if (s_link_ok) xTaskCreate(car_task, "car_tx", 4096, NULL, 5, &s_task);
    s_timer = lv_timer_create(ui_timer_cb, 150, NULL);
    ui_timer_cb(NULL);
}
