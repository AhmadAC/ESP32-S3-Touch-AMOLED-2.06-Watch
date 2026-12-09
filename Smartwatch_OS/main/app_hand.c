// File: Smartwatch_OS/main/app_hand.c
//
// Robot hand remote over ESP-NOW.
//   * 5 touch sliders: thumb, index, middle, ring, pinky (0 = open .. 100 = closed)
//   * preset poses: OPEN / FIST / POINT / PEACE
//   * IMU button: the QMI8658 tilt of the watch (roll / pitch) and turn (yaw) is sent as wrist angles.
//     Hold the watch still for half a second after switching it on (gyro calibration), then press ZERO
//     with the wrist in the neutral pose.
// 25 packets per second; the receiver should relax / hold when they stop.
#include "apps_hub.h"
#include "robot_link.h"
#include "qmi8658.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "APP_HAND";

#define RAD2DEG 57.29578f

static volatile uint8_t s_finger[5];
static volatile bool s_imu_on = false;
static volatile bool s_zero_req = false;
static volatile int8_t s_out_roll, s_out_pitch, s_out_yaw;
static volatile int s_imu_state;          // 0 off, 1 calibrating, 2 running, 3 not found

static volatile bool s_run = false;
static TaskHandle_t s_task = NULL;
static lv_timer_t *s_timer = NULL;
static lv_obj_t *s_sl[5], *s_val[5];
static lv_obj_t *s_imu_lbl, *s_read_lbl;
static bool s_link_ok = false;

static int8_t clamp_deg(float v) {
    if (v > 90.f) v = 90.f;
    if (v < -90.f) v = -90.f;
    return (int8_t)lrintf(v);
}

static void hand_task(void *arg) {
    (void)arg;
    uint8_t seq = 0;
    bool imu_ready = false;
    int calib_left = 0;
    float gbias[3] = {0, 0, 0};
    float roll = 0, pitch = 0, yaw = 0, roll0 = 0, pitch0 = 0, yaw0 = 0;
    bool first = true;
    int64_t last_us = esp_timer_get_time();
    unsigned tick = 0;
    const robot_cfg_t *cfg = robot_cfg();

    while (s_run) {
        bool want = s_imu_on;
        if (want && !imu_ready) {
            imu_ready = qmi8658_init();
            if (imu_ready) { calib_left = 40; gbias[0] = gbias[1] = gbias[2] = 0; first = true; s_imu_state = 1; }
            else { s_imu_on = false; s_imu_state = 3; want = false; }
        } else if (!want && imu_ready) {
            qmi8658_deinit();
            imu_ready = false;
            s_imu_state = 0;
        }

        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_us) / 1e6f;
        last_us = now_us;
        if (dt <= 0.f || dt > 0.2f) dt = 0.02f;

        if (imu_ready) {
            float a[3], g[3];
            if (qmi8658_read(a, g)) {
                if (calib_left > 0) {
                    for (int i = 0; i < 3; i++) gbias[i] += g[i] / 40.f;
                    if (--calib_left == 0) s_imu_state = 2;
                } else {
                    for (int i = 0; i < 3; i++) g[i] -= gbias[i];
                    float roll_acc  = atan2f(a[1], a[2]) * RAD2DEG;
                    float pitch_acc = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD2DEG;
                    if (first) { roll = roll_acc; pitch = pitch_acc; yaw = 0; first = false; }
                    else {
                        roll  = 0.97f * (roll  + g[0] * dt) + 0.03f * roll_acc;
                        pitch = 0.97f * (pitch + g[1] * dt) + 0.03f * pitch_acc;
                        if (fabsf(g[2]) > 0.6f) yaw += g[2] * dt;      // dead band against noise
                    }
                    if (s_zero_req) { roll0 = roll; pitch0 = pitch; yaw0 = yaw; s_zero_req = false; }
                    s_out_roll  = clamp_deg((roll  - roll0)  * cfg->roll_sign);
                    s_out_pitch = clamp_deg((pitch - pitch0) * cfg->pitch_sign);
                    s_out_yaw   = clamp_deg((yaw   - yaw0)   * cfg->yaw_sign);
                }
            }
        } else {
            s_out_roll = s_out_pitch = s_out_yaw = 0;
            s_zero_req = false;
        }

        if ((tick++ & 1) == 0) {                          // every 2nd loop: 25 packets/s
            hand_packet_t p = { .magic = { 'W', 'H' }, .seq = seq++,
                                .flags = (imu_ready && s_imu_state == 2) ? 1 : 0,
                                .roll = s_out_roll, .pitch = s_out_pitch, .yaw = s_out_yaw };
            for (int i = 0; i < 5; i++) p.finger[i] = s_finger[i];
            robot_link_send(&p, sizeof(p));
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (imu_ready) qmi8658_deinit();
    s_imu_state = 0;
    s_task = NULL;
    vTaskDelete(NULL);
}

static void set_fingers(const uint8_t v[5]) {
    for (int i = 0; i < 5; i++) {
        s_finger[i] = v[i];
        lv_slider_set_value(s_sl[i], v[i], LV_ANIM_OFF);
        lv_label_set_text_fmt(s_val[i], "%d", v[i]);
    }
}

static void slider_cb(lv_event_t *e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    int v = lv_slider_get_value(lv_event_get_target(e));
    s_finger[i] = (uint8_t)v;
    lv_label_set_text_fmt(s_val[i], "%d", v);
}

static void preset_cb(lv_event_t *e) {
    static const uint8_t P[4][5] = {
        {   0,   0,   0,   0,   0 },   // OPEN
        { 100, 100, 100, 100, 100 },   // FIST
        { 100,   0, 100, 100, 100 },   // POINT
        { 100,   0,   0, 100, 100 },   // PEACE
    };
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    set_fingers(P[i]);
}

static void imu_cb(lv_event_t *e) {
    (void)e;
    s_imu_on = !s_imu_on;
    if (!s_imu_on) s_imu_state = 0;
}

static void zero_cb(lv_event_t *e) {
    (void)e;
    s_zero_req = true;
}

static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    lv_obj_t *st = apps_status_label();
    if (!st) return;
    if (!s_link_ok) lv_label_set_text(st, "RADIO ERROR");
    else lv_label_set_text_fmt(st, "CH %d  %s", robot_cfg()->channel, robot_link_tx_ok() ? "TX OK" : "TX FAIL");

    bool on = s_imu_on;
    lv_label_set_text(s_imu_lbl, on ? "IMU: ON" : "IMU: OFF");
    lv_obj_t *btn = lv_obj_get_parent(s_imu_lbl);
    lv_obj_set_style_bg_color(btn, on ? lv_color_hex(0x2E7D32) : lv_color_hex(0x2A3342), 0);
    switch (s_imu_state) {
        case 1:  lv_label_set_text(s_read_lbl, "Hold still... calibrating"); break;
        case 2:  lv_label_set_text_fmt(s_read_lbl, "Roll %+d   Pitch %+d   Yaw %+d", s_out_roll, s_out_pitch, s_out_yaw); break;
        case 3:  lv_label_set_text(s_read_lbl, "IMU (QMI8658) not found"); break;
        default: lv_label_set_text(s_read_lbl, "Tilt control off"); break;
    }
}

static void on_close(void) {
    s_imu_on = false;
    s_run = false;
    for (int i = 0; i < 40 && s_task != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));
    robot_link_close();
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
}

void apps_open_hand(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("Robot Hand", lv_color_hex(0xFFB74D), on_close, true);
    if (!root) return;

    s_link_ok = (robot_link_open(ROBOT_HAND) == ESP_OK);
    if (!s_link_ok) ESP_LOGE(TAG, "ESP-NOW could not start");
    memset((void *)s_finger, 0, sizeof(s_finger));
    s_imu_on = false; s_zero_req = false; s_imu_state = 0;
    s_out_roll = s_out_pitch = s_out_yaw = 0;

    static const char *names[5] = { "THUMB", "INDEX", "MIDDLE", "RING", "PINKY" };
    for (int i = 0; i < 5; i++) {
        int x = 20 + i * 76;
        s_sl[i] = lv_slider_create(root);
        lv_obj_set_pos(s_sl[i], x + 11, 72);
        lv_obj_set_size(s_sl[i], 40, 206);               // taller than wide = vertical slider
        lv_slider_set_range(s_sl[i], 0, 100);
        lv_slider_set_value(s_sl[i], 0, LV_ANIM_OFF);
        lv_obj_set_style_bg_color(s_sl[i], lv_color_hex(0x2A3342), LV_PART_MAIN);
        lv_obj_set_style_bg_color(s_sl[i], lv_color_hex(0xFFB74D), LV_PART_INDICATOR);
        lv_obj_set_style_bg_color(s_sl[i], lv_color_white(), LV_PART_KNOB);
        lv_obj_set_style_pad_all(s_sl[i], 8, LV_PART_KNOB);
        lv_obj_add_event_cb(s_sl[i], slider_cb, LV_EVENT_VALUE_CHANGED, (void *)(intptr_t)i);

        lv_obj_t *n = lv_label_create(root);
        lv_label_set_text(n, names[i]);
        lv_obj_set_style_text_font(n, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(n, lv_color_hex(0x9AA5B8), 0);
        lv_obj_set_width(n, 72);
        lv_obj_set_style_text_align(n, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_pos(n, x - 1, 284);

        s_val[i] = lv_label_create(root);
        lv_label_set_text(s_val[i], "0");
        lv_obj_set_style_text_font(s_val[i], &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(s_val[i], lv_color_white(), 0);
        lv_obj_set_width(s_val[i], 72);
        lv_obj_set_style_text_align(s_val[i], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_pos(s_val[i], x - 1, 304);
    }

    static const char *pn[4] = { "OPEN", "FIST", "POINT", "PEACE" };
    for (int i = 0; i < 4; i++) {
        lv_obj_t *b = apps_button(root, 17 + i * 96, 340, 88, 46, lv_color_hex(0x2A3342), pn[i], &lv_font_montserrat_14);
        lv_obj_add_event_cb(b, preset_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }

    lv_obj_t *ib = apps_button(root, 15, 396, 190, 52, lv_color_hex(0x2A3342), "IMU: OFF", &lv_font_montserrat_20);
    s_imu_lbl = lv_obj_get_child(ib, 0);
    lv_obj_add_event_cb(ib, imu_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *zb = apps_button(root, 215, 396, 180, 52, lv_color_hex(0x2A3342), "ZERO", &lv_font_montserrat_20);
    lv_obj_add_event_cb(zb, zero_cb, LV_EVENT_CLICKED, NULL);

    s_read_lbl = lv_label_create(root);
    lv_label_set_text(s_read_lbl, "Tilt control off");
    lv_obj_set_style_text_font(s_read_lbl, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_read_lbl, lv_color_white(), 0);
    lv_obj_set_width(s_read_lbl, 380);
    lv_obj_set_style_text_align(s_read_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_read_lbl, 15, 462);

    s_run = s_link_ok;
    if (s_link_ok) xTaskCreate(hand_task, "hand_tx", 4096, NULL, 5, &s_task);
    s_timer = lv_timer_create(ui_timer_cb, 120, NULL);
    ui_timer_cb(NULL);
}
