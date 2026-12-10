// File: Smartwatch_OS/main/app_dog.c
//
// Dog remote over ESP-NOW. It controls the robot dog (firmware: main/dog_espnow.cpp) exactly like the Car app controls
// the car, and has a second screen with gesture buttons.
//
//   DRIVE screen (same layout and behaviour as the Car app)
//     FORWARD / BACKWARD / LEFT / RIGHT / STOP, a SPEED slider, BARK (where the car has LIGHTS), MODE: HOLD / LATCH,
//     GYRO / ZERO. HOLD: the dog walks only while a button is held. LATCH: FORWARD / BACKWARD keep walking,
//     LEFT / RIGHT steer (tap again to centre), STOP stops. GYRO: tilt the watch forward / back to walk forward / back
//     and roll (or yaw: tap the readout line) to steer; hold the watch still for ~1 s while it calibrates.
//     Letting go / STOP: the dog finishes with a stand pose.
//   GESTURE screen (app_dog_gestures.c)
//     One button per gesture: stand, sit, relax, crawl, leap, steps, four waves, two stretches, bark, beep, volume,
//     obstacle sensor on/off.
//   BOOT button, single click: switch between the two screens (routed here by hardware_button.c).
//
// Link: no pairing and no router. The app broadcasts DISCOVER while it hops over the Wi-Fi channels (6, 1, 11, then the
// rest; the dog's own access point is on channel 6) until the dog answers with a STATUS packet. Header: SEARCH CH n,
// then LINKED CH n and the distance the dog's ultrasonic sensor measures. If the dog is silent for 2.5 s it searches again.
// Control packets go out 20 times a second; the dog stops by itself when they stop (0.5 s).
//
// Optional /sdcard/robot.cfg keys used here: dog_mac (aim at one dog; normally leave out), speed (starting speed),
// turn_throttle, roll_sign / pitch_sign / yaw_sign (flip a gyro axis). Packets: dog_packet_t in robot_link.h.
#include "app_dog.h"
#include "app_dog_internal.h"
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

static const char *TAG = "APP_DOG";

#define RAD2DEG 57.29578f

// ---- gyro tuning (degrees), same values as the Car app ----
#define GYRO_CALIB_SAMPLES   40      // ~1 s at 25 ms per loop
#define GYRO_PITCH_DEAD      10.0f   // no drive inside +-10 deg of the neutral pose
#define GYRO_PITCH_FULL      40.0f   // full speed at +-40 deg
#define GYRO_STEER_DEAD      10.0f
#define GYRO_STEER_FULL      45.0f
#define GYRO_MAX_READ_FAILS  8       // consecutive I2C read failures before the dog is stopped

// ---- link ----
#define LINK_TIMEOUT_US      2500000 // no STATUS for this long: link lost, search again
#define DISCOVER_EVERY_US    150000
#define HOP_EVERY_US         450000
#define GESTURE_HOLD_MS      350     // a gesture is repeated in the control packets for this long (the radio is lossy)
#define UI_TICK_MS           60      // BOOT click latency; the labels refresh every 3rd tick

static const uint8_t HOP_ORDER[13] = { 6, 1, 11, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13 };

enum { D_NONE = 0, D_FWD, D_BACK, D_LEFT, D_RIGHT, D_STOP };
enum { G_OFF = 0, G_CALIB = 1, G_RUN = 2, G_MISSING = 3 };
enum { PAGE_DRIVE = 0, PAGE_GESTURES = 1 };

// ---- drive state (UI thread writes, tx task reads) ----
static volatile int8_t  s_thr = 0, s_steer = 0;
static volatile uint8_t s_cmd = 0;
static uint8_t s_speed = 70;
static bool s_latch = false;

static volatile bool    s_gyro_on = false;
static volatile bool    s_zero_req = false;
static volatile bool    s_steer_yaw = false;
static volatile int     s_gyro_state = G_OFF;
static volatile int8_t  s_g_pitch = 0, s_g_steer = 0;

// ---- gesture state ----
static volatile uint8_t  s_gesture = DOG_G_NONE;
static volatile uint8_t  s_gseq = 0;
static volatile uint32_t s_gesture_until_ms = 0;

// ---- link state (tx task writes, UI timer reads) ----
static volatile bool    s_linked = false;
static volatile uint8_t s_chan = 0;
static volatile uint8_t s_dog_dist = 255;       // cm, 255 = unknown
static volatile uint8_t s_dog_flags = 0;
static uint8_t s_last_chan = 6;                 // survives closing the app: the next search starts here

static portMUX_TYPE s_rx_lock = portMUX_INITIALIZER_UNLOCKED;
static dog_packet_t s_rx_pkt;
static uint8_t s_rx_mac[6];
static bool s_rx_new = false;

static volatile bool s_open = false;
static volatile bool s_run = false;
static volatile bool s_toggle_req = false;      // BOOT click, consumed by the UI timer
static bool s_link_ok = false;                  // ESP-NOW started
static TaskHandle_t s_task = NULL;
static lv_timer_t *s_timer = NULL;
static int s_page = PAGE_DRIVE;

// ---- widgets ----
#define MAX_PAGE_WIDGETS 16
static lv_obj_t *s_drive_w[MAX_PAGE_WIDGETS];   // every widget of the drive screen, shown / hidden together
static int s_n_drive_w = 0;
static lv_obj_t *s_gest_page = NULL;
static lv_obj_t *s_title_lbl, *s_mode_lbl, *s_speed_lbl, *s_read_lbl;
static lv_obj_t *s_gyro_btn, *s_gyro_lbl;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------- drive logic (same as the Car app)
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
    if (s_gyro_on) {                                  // gyro owns the dog: only STOP is accepted, and it ends gyro mode
        if (dir == D_STOP && c == LV_EVENT_PRESSED) { s_gyro_on = false; stop_all(); }
        return;
    }
    if (c == LV_EVENT_PRESSED) press(dir);
    else if (c == LV_EVENT_RELEASED || c == LV_EVENT_PRESS_LOST) release(dir);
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

static void axis_cb(lv_event_t *e) {
    (void)e;
    s_steer_yaw = !s_steer_yaw;
    if (s_gyro_on) { stop_all(); s_zero_req = true; } // new axis: re-centre so the dog does not lurch
}

static void bark_cb(lv_event_t *e) {
    (void)e;
    app_dog_send_gesture(DOG_G_BARK);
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

// ---------------------------------------------------------------- gesture request (LVGL thread)
void app_dog_send_gesture(uint8_t id) {
    if (id == DOG_G_NONE || id >= DOG_G_COUNT) return;
    s_gesture = id;
    s_gesture_until_ms = now_ms() + GESTURE_HOLD_MS;
    s_gseq = (uint8_t)(s_gseq + 1);                   // last: the dog runs the gesture when it sees a new counter
}

// ---------------------------------------------------------------- radio
static void on_rx(const uint8_t *mac, const uint8_t *data, int len) {
    if (len != (int)sizeof(dog_packet_t) || data[0] != 'W' || data[1] != 'D') return;
    if (data[2] != DOG_PKT_STATUS) return;
    portENTER_CRITICAL(&s_rx_lock);
    memcpy(&s_rx_pkt, data, sizeof(s_rx_pkt));
    memcpy(s_rx_mac, mac, 6);
    s_rx_new = true;
    portEXIT_CRITICAL(&s_rx_lock);
}

static int hop_index_of(uint8_t ch) {
    for (int i = 0; i < 13; i++) if (HOP_ORDER[i] == ch) return i;
    return 0;
}

static void send_discover(uint8_t seq) {
    dog_packet_t p = { .magic = { 'W', 'D' }, .type = DOG_PKT_DISCOVER, .seq = seq };
    robot_link_send(&p, sizeof(p));
}

static void send_ctrl(uint8_t seq, int8_t thr, int8_t steer, uint8_t cmd, uint8_t gesture) {
    dog_packet_t p = { .magic = { 'W', 'D' }, .type = DOG_PKT_CTRL, .seq = seq, .throttle = thr, .steer = steer,
                       .cmd = cmd, .speed = s_speed, .gesture = gesture, .gseq = s_gseq };
    robot_link_send(&p, sizeof(p));
}

static void dog_task(void *arg) {
    (void)arg;
    uint8_t seq = 0;
    unsigned tick = 0;
    bool imu_ready = false, zero_pending = false, first = true;
    int calib_left = 0, fails = 0;
    float gbias[3] = {0, 0, 0};
    float roll = 0, pitch = 0, yaw = 0, roll0 = 0, pitch0 = 0, yaw0 = 0;
    int64_t last_us = esp_timer_get_time();
    const robot_cfg_t *cfg = robot_cfg();

    bool linked = false;
    uint8_t dog_mac[6] = {0};
    int hop_i = hop_index_of(s_last_chan);
    int64_t last_rx = 0, last_disc = 0, last_hop = esp_timer_get_time();
    robot_link_set_channel(HOP_ORDER[hop_i]);
    s_chan = robot_link_channel();

    while (s_run) {
        int64_t now = esp_timer_get_time();

        // 1) STATUS from the dog
        dog_packet_t rp; uint8_t rmac[6]; bool have = false;
        portENTER_CRITICAL(&s_rx_lock);
        if (s_rx_new) { rp = s_rx_pkt; memcpy(rmac, s_rx_mac, 6); s_rx_new = false; have = true; }
        portEXIT_CRITICAL(&s_rx_lock);
        if (have) {
            if (!linked && robot_link_set_peer(rmac) == ESP_OK) {
                memcpy(dog_mac, rmac, 6);
                linked = true;
                s_last_chan = robot_link_channel();
                ESP_LOGI(TAG, "linked to %02x:%02x:%02x:%02x:%02x:%02x on channel %d",
                         rmac[0], rmac[1], rmac[2], rmac[3], rmac[4], rmac[5], robot_link_channel());
            }
            if (linked && memcmp(rmac, dog_mac, 6) == 0) {
                last_rx = now;
                s_dog_dist = rp.dist;
                s_dog_flags = rp.flags;
            }
        }

        // 2) link lost -> back to searching (the dog may have changed channel, e.g. it joined a router)
        if (linked && now - last_rx > LINK_TIMEOUT_US) {
            ESP_LOGW(TAG, "link lost, searching again");
            linked = false;
            robot_link_set_peer(NULL);                  // back to broadcast (or the dog_mac from robot.cfg)
            hop_i = hop_index_of(robot_link_channel());
            last_hop = now;
            s_dog_dist = 255;
        }
        s_linked = linked;

        // 3) gyro: same algorithm as the Car app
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
            s_gyro_state = G_OFF;                       // switched off again before the IMU came up
        }

        float dt = (float)(now - last_us) / 1e6f;
        last_us = now;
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
                    float p  = (pitch - pitch0) * cfg->pitch_sign;
                    float st = s_steer_yaw ? (yaw - yaw0) * cfg->yaw_sign : (roll - roll0) * cfg->roll_sign;
                    s_g_pitch = clamp_deg(p);
                    s_g_steer = clamp_deg(st);
                    int sp = s_speed;
                    s_thr   = (int8_t)axis_to_pct(p,  GYRO_PITCH_DEAD, GYRO_PITCH_FULL, sp);
                    s_steer = (int8_t)axis_to_pct(st, GYRO_STEER_DEAD, GYRO_STEER_FULL, sp);
                    update_cmd();
                }
            } else {
                stop_all();                                               // no valid reading: never keep walking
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

        // 4) searching: DISCOVER + channel hopping / linked: control packets, 20 per second
        if (!linked) {
            if (now - last_disc >= DISCOVER_EVERY_US) { send_discover(seq++); last_disc = now; }
            if (now - last_hop >= HOP_EVERY_US) {
                hop_i = (hop_i + 1) % 13;
                robot_link_set_channel(HOP_ORDER[hop_i]);
                last_hop = now;
            }
        } else if ((tick & 1) == 0) {
            uint8_t g = ((int32_t)(s_gesture_until_ms - now_ms()) > 0) ? s_gesture : DOG_G_NONE;
            send_ctrl(seq++, s_thr, s_steer, s_cmd, g);
        }
        tick++;
        s_chan = robot_link_channel();
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    if (imu_ready) qmi8658_deinit();
    s_gyro_state = G_OFF;
    if (linked) {
        for (int i = 0; i < 4; i++) {                // last words: STOP (a few times, radio is lossy)
            send_ctrl(seq++, 0, 0, 0, DOG_G_NONE);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
    s_linked = false;
    s_task = NULL;
    vTaskDelete(NULL);
}

// ---------------------------------------------------------------- UI
static lv_obj_t *track(lv_obj_t *o) {
    if (s_n_drive_w < MAX_PAGE_WIDGETS) s_drive_w[s_n_drive_w++] = o;
    return o;
}

static void set_page(int page) {
    stop_all();                                       // never carry a held button across screens
    if (page == PAGE_GESTURES) { s_gyro_on = false; }
    s_page = page;
    for (int i = 0; i < s_n_drive_w; i++) {
        if (page == PAGE_DRIVE) lv_obj_remove_flag(s_drive_w[i], LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_drive_w[i], LV_OBJ_FLAG_HIDDEN);
    }
    if (s_gest_page) {
        if (page == PAGE_GESTURES) lv_obj_remove_flag(s_gest_page, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_gest_page, LV_OBJ_FLAG_HIDDEN);
    }
    lv_label_set_text(s_title_lbl, page == PAGE_GESTURES ? "GESTURES" : "DRIVE");
    ESP_LOGI(TAG, "screen: %s", page == PAGE_GESTURES ? "gestures" : "drive");
}

static void refresh_labels(void) {
    lv_obj_t *st = apps_status_label();
    if (st) {
        if (!s_link_ok) lv_label_set_text(st, "RADIO ERROR");
        else if (!s_linked) lv_label_set_text_fmt(st, "SEARCH CH %d", (int)s_chan);
        else if (s_dog_flags & DOG_FLAG_SAFETY_LOCK) lv_label_set_text_fmt(st, "LINKED CH %d\nOBSTACLE LOCK", (int)s_chan);
        else if (s_dog_dist != 255) lv_label_set_text_fmt(st, "LINKED CH %d\nDIST %d cm", (int)s_chan, (int)s_dog_dist);
        else lv_label_set_text_fmt(st, "LINKED CH %d", (int)s_chan);
    }
    if (s_page != PAGE_DRIVE) return;

    bool on = s_gyro_on;
    lv_label_set_text(s_gyro_lbl, on ? "GYRO: ON" : "GYRO: OFF");
    lv_obj_set_style_bg_color(s_gyro_btn, on ? lv_color_hex(0x2E7D32) : lv_color_hex(0x2A3342), 0);

    const char *axis = s_steer_yaw ? "Yaw" : "Roll";
    if (!s_link_ok) { lv_label_set_text(s_read_lbl, "RADIO ERROR"); return; }
    switch (s_gyro_state) {
        case G_CALIB:   lv_label_set_text(s_read_lbl, "Hold still... calibrating"); break;
        case G_RUN:     lv_label_set_text_fmt(s_read_lbl, "Pitch %+d  %s %+d", s_g_pitch, axis, s_g_steer); break;
        case G_MISSING: lv_label_set_text(s_read_lbl, "IMU (QMI8658) not found"); break;
        default:        lv_label_set_text_fmt(s_read_lbl, "Steer by %s (tap)", axis); break;
    }
}

static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    static unsigned div = 0;
    if (s_toggle_req) {
        s_toggle_req = false;
        set_page(s_page == PAGE_DRIVE ? PAGE_GESTURES : PAGE_DRIVE);
        refresh_labels();
    }
    if ((div++ % 3) != 0) return;
    refresh_labels();
}

static void on_close(void) {
    s_open = false;
    s_gyro_on = false;
    stop_all();
    s_run = false;
    for (int i = 0; i < 40 && s_task != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));
    robot_link_close();
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    s_n_drive_w = 0;                                  // the widgets are deleted by the hub
    s_gest_page = NULL;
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
    return track(b);
}

bool app_dog_is_open(void) { return s_open; }

void app_dog_boot_click(void) {
    if (s_open) s_toggle_req = true;
}

void apps_open_dog(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("", lv_color_hex(0xF97316), on_close, true);
    if (!root) return;
    s_open = true;

    s_link_ok = (robot_link_open(ROBOT_DOG) == ESP_OK);
    if (!s_link_ok) ESP_LOGE(TAG, "ESP-NOW could not start");
    s_speed = robot_cfg()->speed;
    s_latch = false;
    s_gyro_on = false; s_zero_req = false; s_steer_yaw = false; s_gyro_state = G_OFF;
    s_g_pitch = s_g_steer = 0;
    s_gesture = DOG_G_NONE; s_gesture_until_ms = 0; s_gseq = 0;
    s_linked = false; s_dog_dist = 255; s_dog_flags = 0;
    s_toggle_req = false;
    s_n_drive_w = 0;
    stop_all();
    if (s_link_ok) robot_link_set_rx_cb(on_rx);

    // screen name between the Back button and the link status
    s_title_lbl = lv_label_create(root);
    lv_label_set_text(s_title_lbl, "DRIVE");
    lv_obj_set_style_text_font(s_title_lbl, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_title_lbl, lv_color_hex(0xF97316), 0);
    lv_obj_set_pos(s_title_lbl, 154, 34);

    const uint32_t k = 0x222B3A;
    dpad_btn(root, 145,  62, LV_SYMBOL_UP,    "FORWARD",  D_FWD,   k);
    dpad_btn(root,  15, 144, LV_SYMBOL_LEFT,  "LEFT",     D_LEFT,  k);
    dpad_btn(root, 145, 144, LV_SYMBOL_STOP,  "STOP",     D_STOP,  0x4B5563);
    dpad_btn(root, 275, 144, LV_SYMBOL_RIGHT, "RIGHT",    D_RIGHT, k);
    dpad_btn(root, 145, 226, LV_SYMBOL_DOWN,  "BACKWARD", D_BACK,  k);

    s_speed_lbl = track(lv_label_create(root));
    lv_label_set_text_fmt(s_speed_lbl, "SPEED  %d%%", s_speed);
    lv_obj_set_style_text_font(s_speed_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_speed_lbl, lv_color_hex(0x9AA5B8), 0);
    lv_obj_set_pos(s_speed_lbl, 20, 312);

    // gyro readout (tap = switch the steering axis ROLL <-> YAW)
    s_read_lbl = track(lv_label_create(root));
    lv_label_set_text(s_read_lbl, "Steer by Roll (tap)");
    lv_obj_set_style_text_font(s_read_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_read_lbl, lv_color_hex(0x7DD3FC), 0);
    lv_obj_set_width(s_read_lbl, 240);
    lv_obj_set_style_text_align(s_read_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_pos(s_read_lbl, 150, 312);
    lv_obj_add_flag(s_read_lbl, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(s_read_lbl, 14);
    lv_obj_add_event_cb(s_read_lbl, axis_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *sl = track(lv_slider_create(root));
    lv_obj_set_pos(sl, 24, 342);
    lv_obj_set_size(sl, 362, 18);
    lv_slider_set_range(sl, 20, 100);
    lv_slider_set_value(sl, s_speed, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(sl, lv_color_hex(0x2A3342), LV_PART_MAIN);
    lv_obj_set_style_bg_color(sl, lv_color_hex(0xF97316), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(sl, lv_color_white(), LV_PART_KNOB);
    lv_obj_set_style_pad_all(sl, 6, LV_PART_KNOB);
    lv_obj_add_event_cb(sl, speed_cb, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *bb = track(apps_button(root, 15, 374, 200, 56, lv_color_hex(0xEF6C00), "BARK", &lv_font_montserrat_20));
    lv_obj_add_event_cb(bb, bark_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *mb = track(apps_button(root, 225, 374, 170, 56, lv_color_hex(0x2A3342), "", &lv_font_montserrat_14));
    s_mode_lbl = lv_obj_get_child(mb, 0);
    lv_label_set_text(s_mode_lbl, "MODE: HOLD");
    lv_obj_add_event_cb(mb, mode_cb, LV_EVENT_CLICKED, NULL);

    s_gyro_btn = track(apps_button(root, 15, 438, 200, 56, lv_color_hex(0x2A3342), "GYRO: OFF", &lv_font_montserrat_20));
    s_gyro_lbl = lv_obj_get_child(s_gyro_btn, 0);
    lv_obj_add_event_cb(s_gyro_btn, gyro_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *zb = track(apps_button(root, 225, 438, 170, 56, lv_color_hex(0x2A3342), "ZERO", &lv_font_montserrat_20));
    lv_obj_add_event_cb(zb, zero_cb, LV_EVENT_CLICKED, NULL);

    s_gest_page = app_dog_gestures_create(root);
    s_page = PAGE_DRIVE;
    set_page(PAGE_DRIVE);

    s_run = s_link_ok;
    if (s_link_ok) xTaskCreate(dog_task, "dog_tx", 4608, NULL, 5, &s_task);
    s_timer = lv_timer_create(ui_timer_cb, UI_TICK_MS, NULL);
    refresh_labels();
}
