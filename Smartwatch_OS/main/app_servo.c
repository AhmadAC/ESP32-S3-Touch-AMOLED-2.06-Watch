// File: Smartwatch_OS/main/app_servo.c
//
// Servo remote over ESP-NOW.
//   * Connects to the servo receiver automatically: the app broadcasts a DISCOVER packet and hops through the
//     Wi-Fi channels (starting with `channel=` from /sdcard/robot.cfg, default 1) until a receiver answers.
//     If the link is lost (no STATUS for 2.5 s) it starts searching again by itself.
//   * Slider 0..180 and five preset buttons (0 / 45 / 90 / 135 / 180 degrees).
//   * EDIT opens a small menu: BACK / NEXT step the GPIO the servo receiver drives (default GPIO 10),
//     DONE sends the new pin to the receiver, CANCEL throws the change away. The pin is remembered in NVS.
//   * The watch does not move the servo until you touch the slider or a preset, so connecting never makes
//     the servo jump. Until then the slider follows the angle the receiver reports.
//   * GYRO / AXIS / ZERO: the watch's QMI8658 IMU drives the servo. GYRO switches it on and off (hold the watch
//     still for ~1 s while it calibrates). The servo starts from the angle it already has, so switching GYRO on
//     never makes it jump. AXIS picks what moves it: ROLL, PITCH or YAW. ZERO makes the pose you hold right now
//     the servo centre (90 deg). 1 degree of watch movement = 1 degree of servo, limited to 0..180.
//     While GYRO is on, the slider and presets are locked (they just show the angle).
//   * MOTOR opens a second screen that drives a DC motor through the same receiver: FWD / STOP / REV buttons,
//     a speed slider (0..100 %) and speed buttons (- / 25 / 50 / 75 / 100 / +). The watch sends a MOTOR packet every
//     100 ms while that screen is open, and the motor is stopped when you go back to the servo screen, close the app
//     or lose the link. The receiver needs the small motor addition in robot_receivers/servo_motor_patch.cpp.
// Packets: see servo_packet_t in robot_link.h (receiver: ESP32_Servotest/main/espnow_servo.cpp).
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

static const char *TAG = "APP_SERVO";

#define SERVO_GPIO_DEFAULT   10
#define SERVO_GPIO_MAX       48
#define SERVO_NVS_NS         "smartwatch"
#define SERVO_NVS_KEY        "servo_gpio"

#define LINK_TIMEOUT_US      2500000     // no STATUS for this long: link lost, search again
#define DISCOVER_EVERY_US    150000
#define HOP_EVERY_US         450000
#define CMD_EVERY_US         100000      // keep-alive; real changes go out within one 20 ms tick

#define RAD2DEG              57.29578f
#define GYRO_CALIB_SAMPLES   40          // ~0.8 s at 20 ms per loop
#define GYRO_MAX_READ_FAILS  8           // consecutive I2C failures before gyro control switches itself off

static const uint8_t PRESETS[5] = { 0, 45, 90, 135, 180 };
static const char *AXIS_NAMES[3] = { "ROLL", "PITCH", "YAW" };

// ---- shared state (LVGL thread <-> tx task <-> Wi-Fi rx callback) ----
static volatile uint8_t s_angle = 90;            // what the user last asked for
static volatile bool s_angle_valid = false;      // false until the user touches slider / preset
static volatile uint8_t s_gpio = SERVO_GPIO_DEFAULT;   // committed pin (sent to the receiver)
static volatile bool s_dirty = false;            // send a CMD now

// gyro control (UI thread sets the requests, the tx task owns the IMU)
enum { G_OFF = 0, G_CALIB = 1, G_RUN = 2, G_MISSING = 3 };
static volatile bool s_gyro_on = false;
static volatile bool s_gyro_zero_req = false;
static volatile bool s_gyro_zero_from_button = false;   // ZERO button = centre (90 deg); internal re-zero keeps the angle
static volatile uint8_t s_gyro_axis = 0;         // 0 roll, 1 pitch, 2 yaw
static volatile int s_gyro_state = G_OFF;
static volatile int s_gyro_delta = 0;            // degrees from the neutral pose, for the readout

// DC motor screen (UI thread sets, tx task sends)
static volatile uint8_t s_motor_dir = 0;         // 0 stop, 1 forward, 2 reverse
static volatile uint8_t s_motor_speed = 50;      // 0..100 %
static volatile bool s_motor_active = false;     // motor screen is open: keep sending MOTOR packets
static volatile bool s_motor_dirty = false;
static volatile bool s_motor_used = false;
static volatile uint8_t s_motor_stop_left = 0;   // STOP packets still to send after leaving the motor screen

static volatile int s_state = 0;                 // 0 searching, 1 linked
static volatile uint8_t s_chan = 1;              // channel the radio is on
static volatile uint8_t s_srv_angle = 0;         // reported by the receiver
static volatile uint8_t s_srv_gpio = 0;
static volatile uint8_t s_srv_flags = 0;
static volatile bool s_srv_seen = false;         // at least one STATUS since the link came up
static uint8_t s_srv_mac[6];

static portMUX_TYPE s_rx_lock = portMUX_INITIALIZER_UNLOCKED;
static servo_packet_t s_rx_pkt;
static uint8_t s_rx_mac[6];
static bool s_rx_new = false;

static volatile bool s_run = false;
static volatile bool s_link_ok = false;
static TaskHandle_t s_task = NULL;
static lv_timer_t *s_timer = NULL;

static lv_obj_t *s_slider, *s_angle_lbl, *s_gpio_lbl, *s_info_lbl, *s_gyro_read_lbl;
static lv_obj_t *s_preset_btn[5];
static lv_obj_t *s_gyro_btn, *s_gyro_lbl, *s_axis_lbl;
static bool s_ui_gyro_locked = false;            // what the widgets currently show
static lv_obj_t *s_edit_panel = NULL, *s_edit_gpio_lbl = NULL;
static lv_obj_t *s_motor_panel = NULL, *s_motor_speed_lbl, *s_motor_dir_lbl, *s_motor_slider;
static lv_obj_t *s_motor_btn[3];                 // REV, STOP, FWD
static uint8_t s_edit_gpio = SERVO_GPIO_DEFAULT;

// ---------------------------------------------------------------- helpers
// Same rule as the receiver (ESP32-S3): 19/20 = USB, 22..32 = flash / PSRAM.
static bool gpio_usable(int g) {
    if (g < 0 || g > SERVO_GPIO_MAX) return false;
    if (g == 19 || g == 20) return false;
    if (g >= 22 && g <= 32) return false;
    return true;
}

static uint8_t gpio_step(uint8_t g, int dir) {
    for (int i = 0; i <= SERVO_GPIO_MAX + 1; i++) {
        int n = (int)g + dir;
        if (n > SERVO_GPIO_MAX) n = 0;
        if (n < 0) n = SERVO_GPIO_MAX;
        g = (uint8_t)n;
        if (gpio_usable(g)) return g;
    }
    return g;
}

static void gpio_load(void) {
    nvs_handle_t h;
    uint8_t g = SERVO_GPIO_DEFAULT;
    if (nvs_open(SERVO_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        uint8_t v;
        if (nvs_get_u8(h, SERVO_NVS_KEY, &v) == ESP_OK && gpio_usable(v)) g = v;
        nvs_close(h);
    }
    s_gpio = g;
}

static void gpio_save(uint8_t g) {
    nvs_handle_t h;
    if (nvs_open(SERVO_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, SERVO_NVS_KEY, g);
        nvs_commit(h);
        nvs_close(h);
    }
}

// ---------------------------------------------------------------- radio
static void on_rx(const uint8_t *mac, const uint8_t *data, int len) {
    if (len != (int)sizeof(servo_packet_t) || data[0] != 'W' || data[1] != 'S') return;
    if (data[2] != SERVO_PKT_STATUS) return;
    portENTER_CRITICAL(&s_rx_lock);
    memcpy(&s_rx_pkt, data, sizeof(s_rx_pkt));
    memcpy(s_rx_mac, mac, 6);
    s_rx_new = true;
    portEXIT_CRITICAL(&s_rx_lock);
}

static void send_pkt(uint8_t type, uint8_t seq) {
    servo_packet_t p = { .magic = { 'W', 'S' }, .type = type, .seq = seq,
                         .angle = s_angle, .gpio = s_gpio,
                         .flags = s_angle_valid ? SERVO_CMD_ANGLE_VALID : 0, .channel = 0 };
    robot_link_send(&p, sizeof(p));
}

static void send_motor(uint8_t seq) {
    uint8_t dir = s_motor_active ? s_motor_dir : 0;
    servo_packet_t p = { .magic = { 'W', 'S' }, .type = SERVO_PKT_MOTOR, .seq = seq,
                         .angle = dir ? s_motor_speed : 0, .gpio = 0,
                         .flags = dir == 1 ? SERVO_MOTOR_FWD : (dir == 2 ? SERVO_MOTOR_REV : 0), .channel = 0 };
    robot_link_send(&p, sizeof(p));
}

static float wrap180(float d) {
    while (d > 180.f) d -= 360.f;
    while (d < -180.f) d += 360.f;
    return d;
}

static void servo_task(void *arg) {
    (void)arg;
    uint8_t seq = 0;
    // gyro state (only this task touches the IMU)
    bool imu_ready = false, first = true;
    int calib_left = 0, fails = 0;
    float gbias[3] = { 0, 0, 0 };
    float att[3] = { 0, 0, 0 };                      // roll, pitch, yaw in degrees
    float att0 = 0;                                  // pose (on the chosen axis) that maps to `base`
    float base = 90.f;                               // servo angle that the neutral pose maps to
    uint8_t last_axis = 0;
    int64_t last_us = esp_timer_get_time();
    const robot_cfg_t *cfg = robot_cfg();
    uint8_t ch = robot_cfg()->channel;
    int64_t last_rx = 0, last_disc = 0, last_hop = esp_timer_get_time(), last_cmd = 0, last_motor = 0;
    bool linked = false;

    s_chan = robot_link_channel();
    while (s_run) {
        int64_t now = esp_timer_get_time();

        // 1) STATUS from a receiver
        servo_packet_t rp; uint8_t rmac[6]; bool have = false;
        portENTER_CRITICAL(&s_rx_lock);
        if (s_rx_new) { rp = s_rx_pkt; memcpy(rmac, s_rx_mac, 6); s_rx_new = false; have = true; }
        portEXIT_CRITICAL(&s_rx_lock);
        if (have) {
            if (!linked) {
                if (robot_link_set_peer(rmac) == ESP_OK) {
                    memcpy(s_srv_mac, rmac, 6);
                    linked = true;
                    s_srv_seen = false;
                    s_dirty = true;                     // tell the receiver which GPIO we want, right away
                    ESP_LOGI(TAG, "linked to %02x:%02x:%02x:%02x:%02x:%02x on channel %d",
                             rmac[0], rmac[1], rmac[2], rmac[3], rmac[4], rmac[5], robot_link_channel());
                }
            }
            if (linked && memcmp(rmac, s_srv_mac, 6) == 0) {
                last_rx = now;
                s_srv_angle = rp.angle;
                s_srv_gpio = rp.gpio;
                s_srv_flags = rp.flags;
                s_srv_seen = true;
            }
        }

        // 2) link lost -> back to searching
        if (linked && now - last_rx > LINK_TIMEOUT_US) {
            ESP_LOGW(TAG, "link lost, searching again");
            linked = false;
            s_motor_dir = 0;                            // never resume a running motor when the link comes back
            robot_link_set_peer(NULL);                  // back to broadcast (or the servo_mac from robot.cfg)
            last_hop = now;
        }
        s_state = linked ? 1 : 0;

        // 2b) gyro: the IMU decides the servo angle
        {
            int64_t t = esp_timer_get_time();
            float dt = (float)(t - last_us) / 1e6f;
            last_us = t;
            if (dt <= 0.f || dt > 0.2f) dt = 0.02f;

            bool want = s_gyro_on;
            if (want && !imu_ready) {
                imu_ready = qmi8658_init();
                if (imu_ready) {
                    calib_left = GYRO_CALIB_SAMPLES; fails = 0; first = true;
                    gbias[0] = gbias[1] = gbias[2] = 0;
                    s_gyro_state = G_CALIB;
                } else {
                    s_gyro_on = false; s_gyro_state = G_MISSING; want = false;
                }
            } else if (!want && imu_ready) {
                qmi8658_deinit();
                imu_ready = false;
                if (s_gyro_state != G_MISSING) s_gyro_state = G_OFF;
            } else if (!want && s_gyro_state == G_CALIB) {
                s_gyro_state = G_OFF;               // switched off again before the IMU came up
            }

            if (imu_ready) {
                float a[3], g[3];
                if (qmi8658_read(a, g)) {
                    fails = 0;
                    if (calib_left > 0) {
                        for (int i = 0; i < 3; i++) gbias[i] += g[i] / (float)GYRO_CALIB_SAMPLES;
                        if (--calib_left == 0) {
                            // Start from the angle the servo has now, so turning GYRO on never makes it jump.
                            base = s_angle_valid ? (float)s_angle : (s_srv_seen ? (float)s_srv_angle : 90.f);
                            s_gyro_zero_req = true;
                            s_gyro_state = G_RUN;
                        }
                    } else {
                        for (int i = 0; i < 3; i++) g[i] -= gbias[i];
                        float roll_acc  = atan2f(a[1], a[2]) * RAD2DEG;
                        float pitch_acc = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD2DEG;
                        if (first) { att[0] = roll_acc; att[1] = pitch_acc; att[2] = 0; first = false; }
                        else {
                            att[0] = 0.97f * (att[0] + g[0] * dt) + 0.03f * roll_acc;
                            att[1] = 0.97f * (att[1] + g[1] * dt) + 0.03f * pitch_acc;
                            if (fabsf(g[2]) > 0.6f) att[2] += g[2] * dt;      // dead band against noise
                        }
                        uint8_t ax = s_gyro_axis;
                        float sign = ax == 0 ? (float)cfg->roll_sign : (ax == 1 ? (float)cfg->pitch_sign : (float)cfg->yaw_sign);
                        if (ax != last_axis) {      // new axis: keep the servo where it is
                            base = (float)s_angle; att0 = att[ax]; last_axis = ax;
                        }
                        if (s_gyro_zero_req) {      // ZERO (or first run): this pose = `base`
                            att0 = att[ax];
                            s_gyro_zero_req = false;
                            if (calib_left == 0 && s_gyro_state == G_RUN && s_gyro_zero_from_button) base = 90.f;
                            s_gyro_zero_from_button = false;
                        }
                        float d = wrap180(att[ax] - att0) * sign;
                        float tgt = base + d;
                        if (tgt < 0.f) tgt = 0.f;
                        if (tgt > 180.f) tgt = 180.f;
                        int v = (int)lrintf(tgt);
                        s_gyro_delta = (int)lrintf(d);
                        if (v != (int)s_angle || !s_angle_valid) {
                            s_angle = (uint8_t)v;
                            s_angle_valid = true;
                            s_dirty = true;
                        }
                    }
                } else if (++fails >= GYRO_MAX_READ_FAILS) {
                    ESP_LOGE(TAG, "IMU read failed %d times: gyro control off", fails);
                    s_gyro_on = false;
                    s_gyro_state = G_MISSING;
                }
            } else {
                s_gyro_zero_req = false;
                s_gyro_zero_from_button = false;
            }
        }

        // 3) searching: DISCOVER broadcast + channel hopping / linked: CMD
        if (!linked) {
            if (now - last_disc >= DISCOVER_EVERY_US) { send_pkt(SERVO_PKT_DISCOVER, seq++); last_disc = now; }
            if (now - last_hop >= HOP_EVERY_US) {
                ch = (uint8_t)(ch % 13 + 1);
                robot_link_set_channel(ch);
                last_hop = now;
            }
        } else if (s_dirty || now - last_cmd >= CMD_EVERY_US) {
            s_dirty = false;
            send_pkt(SERVO_PKT_CMD, seq++);
            last_cmd = now;
        }

        // 4) DC motor: keep-alive every 100 ms while its screen is open (the receiver stops the motor if it goes quiet)
        if (linked) {
            if (s_motor_active) {
                if (s_motor_dirty || now - last_motor >= CMD_EVERY_US) {
                    s_motor_dirty = false;
                    send_motor(seq++);
                    last_motor = now;
                }
            } else if (s_motor_stop_left > 0) {
                s_motor_stop_left--;
                send_motor(seq++);
            }
        }
        s_chan = robot_link_channel();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (linked && s_motor_used) {                       // app closed: make sure the motor is stopped
        s_motor_active = false;
        for (int i = 0; i < 4; i++) { send_motor(seq++); vTaskDelay(pdMS_TO_TICKS(15)); }
    }
    if (imu_ready) qmi8658_deinit();
    s_gyro_state = G_OFF;
    s_task = NULL;
    vTaskDelete(NULL);
}

// ---------------------------------------------------------------- UI
static void show_angle(int v) {
    lv_label_set_text_fmt(s_angle_lbl, "%d", v);
}

static void set_angle_user(int v) {
    if (v < 0) v = 0;
    if (v > 180) v = 180;
    s_angle = (uint8_t)v;
    s_angle_valid = true;
    s_dirty = true;
    lv_slider_set_value(s_slider, v, LV_ANIM_OFF);
    show_angle(v);
}

static void slider_cb(lv_event_t *e) {
    if (s_gyro_on) return;
    set_angle_user(lv_slider_get_value(lv_event_get_target(e)));
}

static void preset_cb(lv_event_t *e) {
    if (s_gyro_on) return;                              // gyro owns the angle
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    set_angle_user(PRESETS[i]);
}

static void gyro_cb(lv_event_t *e) {
    (void)e;
    if (!s_link_ok) return;
    bool on = !s_gyro_on;
    if (on) s_gyro_state = G_CALIB;                     // the task confirms / corrects this
    s_gyro_on = on;
}

static void axis_cb(lv_event_t *e) {
    (void)e;
    s_gyro_axis = (uint8_t)((s_gyro_axis + 1) % 3);
    lv_label_set_text(s_axis_lbl, AXIS_NAMES[s_gyro_axis]);
}

static void zero_cb(lv_event_t *e) {
    (void)e;
    if (!s_gyro_on) return;
    s_gyro_zero_from_button = true;
    s_gyro_zero_req = true;
}

static void edit_refresh(void) {
    if (s_edit_gpio_lbl) lv_label_set_text_fmt(s_edit_gpio_lbl, "%d", s_edit_gpio);
}

static void edit_close(void) {
    if (s_edit_panel) { lv_obj_delete(s_edit_panel); s_edit_panel = NULL; s_edit_gpio_lbl = NULL; }
}

static void edit_back_cb(lv_event_t *e) { (void)e; s_edit_gpio = gpio_step(s_edit_gpio, -1); edit_refresh(); }
static void edit_next_cb(lv_event_t *e) { (void)e; s_edit_gpio = gpio_step(s_edit_gpio, +1); edit_refresh(); }
static void edit_cancel_cb(lv_event_t *e) { (void)e; edit_close(); }

static void edit_done_cb(lv_event_t *e) {
    (void)e;
    if (s_edit_gpio != s_gpio) {
        s_gpio = s_edit_gpio;
        gpio_save(s_gpio);
        s_dirty = true;                                 // the receiver switches pins when it gets the next CMD
        lv_label_set_text_fmt(s_gpio_lbl, "GPIO %d", s_gpio);
    }
    edit_close();
}

static lv_obj_t *label(lv_obj_t *parent, const char *text, const lv_font_t *font, lv_color_t col, int x, int y, int w) {
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, col, 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_width(l, w);
    lv_obj_set_pos(l, x, y);
    return l;
}

static void edit_cb(lv_event_t *e) {
    (void)e;
    if (s_edit_panel) return;
    s_edit_gpio = s_gpio;

    lv_obj_t *root = lv_obj_get_parent(s_slider);
    s_edit_panel = lv_obj_create(root);
    lv_obj_remove_style_all(s_edit_panel);
    lv_obj_set_pos(s_edit_panel, 0, 84);
    lv_obj_set_size(s_edit_panel, 410, 418);
    lv_obj_set_style_bg_color(s_edit_panel, lv_color_hex(0x0B0F19), 0);
    lv_obj_set_style_bg_opa(s_edit_panel, LV_OPA_COVER, 0);
    lv_obj_add_flag(s_edit_panel, LV_OBJ_FLAG_CLICKABLE);          // swallow touches: the main screen is underneath
    lv_obj_remove_flag(s_edit_panel, LV_OBJ_FLAG_SCROLLABLE);

    label(s_edit_panel, "Servo GPIO", &lv_font_montserrat_20, lv_color_hex(0x26C6DA), 15, 6, 380);
    s_edit_gpio_lbl = label(s_edit_panel, "", &lv_font_montserrat_48, lv_color_white(), 15, 50, 380);
    edit_refresh();

    lv_obj_t *b = apps_button(s_edit_panel, 30, 140, 150, 70, lv_color_hex(0x2A3342), LV_SYMBOL_LEFT " BACK", &lv_font_montserrat_20);
    lv_obj_add_event_cb(b, edit_back_cb, LV_EVENT_CLICKED, NULL);
    b = apps_button(s_edit_panel, 230, 140, 150, 70, lv_color_hex(0x2A3342), "NEXT " LV_SYMBOL_RIGHT, &lv_font_montserrat_20);
    lv_obj_add_event_cb(b, edit_next_cb, LV_EVENT_CLICKED, NULL);

    label(s_edit_panel, "Pins 19, 20 and 22-32 are skipped (reserved on the ESP32-S3).\nDONE sends the pin to the servo.",
          &lv_font_montserrat_14, lv_color_hex(0x9AA5B8), 15, 226, 380);

    b = apps_button(s_edit_panel, 30, 300, 150, 62, lv_color_hex(0x2E7D32), "DONE", &lv_font_montserrat_20);
    lv_obj_add_event_cb(b, edit_done_cb, LV_EVENT_CLICKED, NULL);
    b = apps_button(s_edit_panel, 230, 300, 150, 62, lv_color_hex(0x2A3342), "CANCEL", &lv_font_montserrat_20);
    lv_obj_add_event_cb(b, edit_cancel_cb, LV_EVENT_CLICKED, NULL);
}

// ---------------------------------------------------------------- DC motor screen
#define MOTOR_STEP 5

static void motor_refresh(void) {
    if (!s_motor_panel) return;
    int dir = s_motor_dir, spd = s_motor_speed;
    lv_label_set_text_fmt(s_motor_speed_lbl, "%d%%", spd);
    if (s_state != 1) {
        lv_label_set_text(s_motor_dir_lbl, "Waiting for the receiver...");
        lv_obj_set_style_text_color(s_motor_dir_lbl, lv_color_hex(0x9AA5B8), 0);
    } else if (dir == 1) {
        lv_label_set_text(s_motor_dir_lbl, "FORWARD");
        lv_obj_set_style_text_color(s_motor_dir_lbl, lv_color_hex(0x66BB6A), 0);
    } else if (dir == 2) {
        lv_label_set_text(s_motor_dir_lbl, "REVERSE");
        lv_obj_set_style_text_color(s_motor_dir_lbl, lv_color_hex(0xFFA726), 0);
    } else {
        lv_label_set_text(s_motor_dir_lbl, "STOPPED");
        lv_obj_set_style_text_color(s_motor_dir_lbl, lv_color_hex(0xEF5350), 0);
    }
    lv_obj_set_style_bg_color(s_motor_btn[0], dir == 2 ? lv_color_hex(0xEF6C00) : lv_color_hex(0x2A3342), 0);
    lv_obj_set_style_bg_color(s_motor_btn[1], dir == 0 ? lv_color_hex(0xC62828) : lv_color_hex(0x2A3342), 0);
    lv_obj_set_style_bg_color(s_motor_btn[2], dir == 1 ? lv_color_hex(0x2E7D32) : lv_color_hex(0x2A3342), 0);
    if (!lv_obj_has_state(s_motor_slider, LV_STATE_PRESSED)) lv_slider_set_value(s_motor_slider, spd, LV_ANIM_OFF);
}

static void motor_set_speed(int v) {
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    s_motor_speed = (uint8_t)v;
    s_motor_dirty = true;
    motor_refresh();
}

static void motor_dir_cb(lv_event_t *e) {
    int d = (int)(intptr_t)lv_event_get_user_data(e);
    if (d != 0 && s_state != 1) return;                             // no receiver yet: nothing to drive
    if (d != 0 && s_motor_speed == 0) s_motor_speed = 50;           // FWD / REV with the speed at 0 would look dead
    if (d != 0) s_motor_used = true;
    s_motor_dir = (uint8_t)d;
    s_motor_dirty = true;
    motor_refresh();
}

static void motor_slider_cb(lv_event_t *e) { motor_set_speed(lv_slider_get_value(lv_event_get_target(e))); }

static void motor_speed_btn_cb(lv_event_t *e) {
    int v = (int)(intptr_t)lv_event_get_user_data(e);               // 0..100 = preset, 1000 = minus, 1001 = plus
    if (v == 1000) motor_set_speed((int)s_motor_speed - MOTOR_STEP);
    else if (v == 1001) motor_set_speed((int)s_motor_speed + MOTOR_STEP);
    else motor_set_speed(v);
}

static void motor_close(void) {
    s_motor_dir = 0;                                                // always stop when leaving the screen
    s_motor_active = false;
    s_motor_stop_left = 6;                                          // a few STOP packets, in case one is lost
    if (s_motor_panel) { lv_obj_delete(s_motor_panel); s_motor_panel = NULL; }
}

static void motor_back_cb(lv_event_t *e) { (void)e; motor_close(); }

static void motor_open_cb(lv_event_t *e) {
    (void)e;
    if (s_motor_panel || s_edit_panel) return;
    s_motor_dir = 0;
    s_motor_stop_left = 0;
    s_motor_dirty = true;
    s_motor_active = true;                                          // starts the 100 ms MOTOR keep-alive (stopped)

    lv_obj_t *root = lv_obj_get_parent(s_slider);
    s_motor_panel = lv_obj_create(root);
    lv_obj_remove_style_all(s_motor_panel);
    lv_obj_set_pos(s_motor_panel, 0, 84);
    lv_obj_set_size(s_motor_panel, 410, 418);
    lv_obj_set_style_bg_color(s_motor_panel, lv_color_hex(0x0B0F19), 0);
    lv_obj_set_style_bg_opa(s_motor_panel, LV_OPA_COVER, 0);
    lv_obj_add_flag(s_motor_panel, LV_OBJ_FLAG_CLICKABLE);          // swallow touches: the servo screen is underneath
    lv_obj_remove_flag(s_motor_panel, LV_OBJ_FLAG_SCROLLABLE);

    label(s_motor_panel, "DC motor", &lv_font_montserrat_20, lv_color_hex(0xFFA726), 15, 2, 380);
    s_motor_speed_lbl = label(s_motor_panel, "", &lv_font_montserrat_48, lv_color_white(), 15, 30, 380);
    s_motor_dir_lbl = label(s_motor_panel, "", &lv_font_montserrat_20, lv_color_white(), 15, 90, 380);

    static const char *dn[3] = { "REV", "STOP", "FWD" };
    for (int i = 0; i < 3; i++) {
        s_motor_btn[i] = apps_button(s_motor_panel, 15 + i * 131, 126, 118, 76, lv_color_hex(0x2A3342), dn[i], &lv_font_montserrat_20);
        lv_obj_add_event_cb(s_motor_btn[i], motor_dir_cb, LV_EVENT_CLICKED, (void *)(intptr_t)(i == 0 ? 2 : (i == 1 ? 0 : 1)));
    }

    s_motor_slider = lv_slider_create(s_motor_panel);
    lv_obj_set_pos(s_motor_slider, 40, 226);
    lv_obj_set_size(s_motor_slider, 330, 30);
    lv_slider_set_range(s_motor_slider, 0, 100);
    lv_obj_set_style_bg_color(s_motor_slider, lv_color_hex(0x2A3342), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_motor_slider, lv_color_hex(0xFFA726), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_motor_slider, lv_color_white(), LV_PART_KNOB);
    lv_obj_set_style_pad_all(s_motor_slider, 10, LV_PART_KNOB);
    lv_obj_set_ext_click_area(s_motor_slider, 14);
    lv_obj_add_event_cb(s_motor_slider, motor_slider_cb, LV_EVENT_VALUE_CHANGED, NULL);

    static const char *sn[6] = { "-", "25", "50", "75", "100", "+" };
    static const int sv[6] = { 1000, 25, 50, 75, 100, 1001 };
    for (int i = 0; i < 6; i++) {
        lv_obj_t *b = apps_button(s_motor_panel, 15 + i * 64, 266, 58, 52, lv_color_hex(0x2A3342), sn[i], &lv_font_montserrat_20);
        lv_obj_add_event_cb(b, motor_speed_btn_cb, LV_EVENT_CLICKED, (void *)(intptr_t)sv[i]);
    }

    label(s_motor_panel, "Needs the motor addition on the receiver.\nThe motor stops when you leave this screen.",
          &lv_font_montserrat_14, lv_color_hex(0x9AA5B8), 15, 326, 380);

    lv_obj_t *bb = apps_button(s_motor_panel, 95, 366, 220, 48, lv_color_hex(0x00838F), LV_SYMBOL_LEFT " SERVO", &lv_font_montserrat_20);
    lv_obj_add_event_cb(bb, motor_back_cb, LV_EVENT_CLICKED, NULL);
    motor_refresh();
}

static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    lv_obj_t *st = apps_status_label();
    if (!st) return;

    bool linked = (s_state == 1);
    if (!s_link_ok) lv_label_set_text(st, "RADIO ERROR");
    else if (linked) lv_label_set_text_fmt(st, "LINKED  CH %d", s_chan);
    else lv_label_set_text_fmt(st, "SEARCH  CH %d", s_chan);

    // gyro: widgets follow the angle and are locked while it is on
    bool gon = s_gyro_on;
    if (gon != s_ui_gyro_locked) {
        s_ui_gyro_locked = gon;
        if (gon) lv_obj_add_state(s_slider, LV_STATE_DISABLED); else lv_obj_remove_state(s_slider, LV_STATE_DISABLED);
        for (int i = 0; i < 5; i++) {
            if (gon) lv_obj_add_state(s_preset_btn[i], LV_STATE_DISABLED); else lv_obj_remove_state(s_preset_btn[i], LV_STATE_DISABLED);
        }
        lv_obj_set_style_bg_color(s_gyro_btn, gon ? lv_color_hex(0x2E7D32) : lv_color_hex(0x2A3342), 0);
        lv_label_set_text(s_gyro_lbl, gon ? "GYRO ON" : "GYRO OFF");
    }
    switch (s_gyro_state) {
        case G_CALIB:   lv_label_set_text(s_gyro_read_lbl, "Hold still... calibrating"); break;
        case G_RUN:     lv_label_set_text_fmt(s_gyro_read_lbl, "%s %+d deg  ->  servo %d", AXIS_NAMES[s_gyro_axis], s_gyro_delta, s_angle); break;
        case G_MISSING: lv_label_set_text(s_gyro_read_lbl, "IMU (QMI8658) not found"); break;
        default:        lv_label_set_text(s_gyro_read_lbl, "Gyro off. ZERO = centre (90)"); break;
    }
    if (gon && s_angle_valid && !lv_obj_has_state(s_slider, LV_STATE_PRESSED)) {
        lv_slider_set_value(s_slider, s_angle, LV_ANIM_OFF);
        show_angle(s_angle);
    }

    // Until the user moves something, show what the servo reports
    if (!s_angle_valid && linked && s_srv_seen && !lv_obj_has_state(s_slider, LV_STATE_PRESSED)) {
        lv_slider_set_value(s_slider, s_srv_angle, LV_ANIM_OFF);
        show_angle(s_srv_angle);
    }

    motor_refresh();                                    // no-op unless the motor screen is open

    if (!s_link_ok) {
        lv_label_set_text(s_info_lbl, "ESP-NOW could not start.\nTurn the hotspot off and try again.");
    } else if (!linked) {
        lv_label_set_text(s_info_lbl, "Searching for a servo receiver...\nPower it on, it connects by itself.");
    } else if (s_srv_seen && (s_srv_flags & SERVO_STATUS_GPIO_REJECTED)) {
        lv_label_set_text_fmt(s_info_lbl, "GPIO %d refused (invalid or in use).\nServo still drives GPIO %d.", s_gpio, s_srv_gpio);
    } else if (s_srv_seen && s_srv_gpio != s_gpio) {
        lv_label_set_text_fmt(s_info_lbl, "Servo %02X:%02X:%02X  switching to GPIO %d...", s_srv_mac[3], s_srv_mac[4], s_srv_mac[5], s_gpio);
    } else {
        lv_label_set_text_fmt(s_info_lbl, "Servo %02X:%02X:%02X connected\nreports %d deg on GPIO %d",
                              s_srv_mac[3], s_srv_mac[4], s_srv_mac[5], s_srv_angle, s_srv_gpio);
    }
}

static void on_close(void) {
    s_motor_dir = 0;                                    // the tx task sends the final STOP packets when it ends
    s_motor_active = false;
    s_gyro_on = false;
    s_run = false;
    for (int i = 0; i < 40 && s_task != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));
    robot_link_set_rx_cb(NULL);
    robot_link_close();
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    s_gyro_state = G_OFF;
    s_edit_panel = NULL;                                // deleted together with the app root
    s_motor_panel = NULL;
    s_edit_gpio_lbl = NULL;
}

void apps_open_servo(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("Servo", lv_color_hex(0x26C6DA), on_close, true);
    if (!root) return;

    gpio_load();
    s_angle = 90; s_angle_valid = false; s_dirty = false;
    s_state = 0; s_srv_seen = false; s_srv_flags = 0; s_srv_angle = 0; s_srv_gpio = 0;
    s_rx_new = false;
    s_motor_dir = 0; s_motor_speed = 50; s_motor_active = false; s_motor_dirty = false; s_motor_used = false; s_motor_stop_left = 0;
    s_motor_panel = NULL;
    s_gyro_on = false; s_gyro_zero_req = false; s_gyro_zero_from_button = false;
    s_gyro_state = G_OFF; s_gyro_delta = 0; s_ui_gyro_locked = false;

    robot_link_set_rx_cb(on_rx);
    s_link_ok = (robot_link_open(ROBOT_SERVO) == ESP_OK);
    if (!s_link_ok) { robot_link_set_rx_cb(NULL); ESP_LOGE(TAG, "ESP-NOW could not start"); }

    // big angle readout + slider
    s_angle_lbl = label(root, "90", &lv_font_montserrat_48, lv_color_white(), 15, 78, 380);
    label(root, "degrees", &lv_font_montserrat_14, lv_color_hex(0x9AA5B8), 15, 134, 380);

    s_slider = lv_slider_create(root);
    lv_obj_set_pos(s_slider, 40, 166);
    lv_obj_set_size(s_slider, 330, 30);                  // wider than tall = horizontal slider
    lv_slider_set_range(s_slider, 0, 180);
    lv_slider_set_value(s_slider, 90, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_slider, lv_color_hex(0x2A3342), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_slider, lv_color_hex(0x26C6DA), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_slider, lv_color_white(), LV_PART_KNOB);
    lv_obj_set_style_pad_all(s_slider, 10, LV_PART_KNOB);
    lv_obj_set_ext_click_area(s_slider, 14);
    lv_obj_add_event_cb(s_slider, slider_cb, LV_EVENT_VALUE_CHANGED, NULL);
    label(root, "0", &lv_font_montserrat_14, lv_color_hex(0x9AA5B8), 30, 200, 40);
    label(root, "180", &lv_font_montserrat_14, lv_color_hex(0x9AA5B8), 340, 200, 40);

    // preset positions
    static const char *pn[5] = { "0", "45", "90", "135", "180" };
    for (int i = 0; i < 5; i++) {
        lv_obj_t *b = apps_button(root, 23 + i * 74, 226, 68, 56, lv_color_hex(0x2A3342), pn[i], &lv_font_montserrat_20);
        s_preset_btn[i] = b;
        lv_obj_add_event_cb(b, preset_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }

    // GPIO + EDIT
    char buf[16];
    snprintf(buf, sizeof(buf), "GPIO %d", s_gpio);
    s_gpio_lbl = label(root, buf, &lv_font_montserrat_32, lv_color_white(), 5, 300, 150);
    lv_obj_t *eb = apps_button(root, 160, 290, 100, 54, lv_color_hex(0x00838F), "EDIT", &lv_font_montserrat_20);
    lv_obj_add_event_cb(eb, edit_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *mb = apps_button(root, 270, 290, 125, 54, lv_color_hex(0xEF6C00), "MOTOR", &lv_font_montserrat_20);
    lv_obj_add_event_cb(mb, motor_open_cb, LV_EVENT_CLICKED, NULL);

    // GYRO / AXIS / ZERO
    s_gyro_btn = apps_button(root, 15, 354, 140, 54, lv_color_hex(0x2A3342), "GYRO OFF", &lv_font_montserrat_20);
    s_gyro_lbl = lv_obj_get_child(s_gyro_btn, 0);
    lv_obj_add_event_cb(s_gyro_btn, gyro_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *ab = apps_button(root, 163, 354, 110, 54, lv_color_hex(0x2A3342), AXIS_NAMES[s_gyro_axis], &lv_font_montserrat_20);
    s_axis_lbl = lv_obj_get_child(ab, 0);
    lv_obj_add_event_cb(ab, axis_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *zb = apps_button(root, 281, 354, 114, 54, lv_color_hex(0x2A3342), "ZERO", &lv_font_montserrat_20);
    lv_obj_add_event_cb(zb, zero_cb, LV_EVENT_CLICKED, NULL);
    s_gyro_read_lbl = label(root, "", &lv_font_montserrat_14, lv_color_white(), 15, 414, 380);

    s_info_lbl = label(root, "", &lv_font_montserrat_14, lv_color_hex(0x9AA5B8), 25, 436, 360);
    lv_label_set_long_mode(s_info_lbl, LV_LABEL_LONG_WRAP);

    s_run = s_link_ok;
    if (s_link_ok) xTaskCreate(servo_task, "servo_tx", 5120, NULL, 5, &s_task);
    s_timer = lv_timer_create(ui_timer_cb, 120, NULL);
    ui_timer_cb(NULL);
}
