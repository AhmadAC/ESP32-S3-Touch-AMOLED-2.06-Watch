// File: Smartwatch_OS/main/app_dog.c
//
// Dog remote over ESP-NOW. It controls the robot dog (firmware: main/dog_espnow.cpp).
//
//   One scrolling screen (app_dog_ui.c), swipe up / down. Sections:
//     MOTION   STOP, Stand, Sit, Crawl, Leap, Stretch Dn, Stretch Bk, Step Fwd, Step Bwd (same buttons as the web app)
//     TRICKS   four waves, relax
//     SOUND    bark, beep, volume - / +
//     SENSOR   obstacle sensor on / off, live distance, safety halt threshold, tripped / cleared action and audio
//     GYRO     speed slider, GYRO on / off, ZERO. GYRO: tilt the watch forward / back to walk forward / back and roll
//              (or yaw: tap the readout line) to steer; hold the watch still for ~1 s while it calibrates.
//   BOOT button, single click: scroll to the next section (routed here by hardware_button.c).
//
// Obstacle sensor. Like the web app, the watch does the thinking: the dog reports its ultrasonic distance and whether the
// sensor is armed in every STATUS packet. While armed, a reading below the threshold TRIPS (action + audio run once);
// two readings at or above the threshold in a row CLEAR it (action + audio run once). Tripped actions: Sit, Stop, Walk Back,
// None. Cleared actions: Stand Up, Walk Fwd, None. Audio: Test Tone (beep), Dog Bark, Mute. A tripped action other than
// None ends gyro mode first so the gyro cannot walk the dog on. The ENABLED / DISABLED button sends the dog's own
// "sensor on / off" toggle gesture and shows the armed flag the dog reports. The threshold and the four choices are
// kept in flash (NVS namespace "dogapp"). The dog's built-in safety halt keeps the threshold stored in the dog.
//
// Link: no pairing and no router. The app broadcasts DISCOVER while it hops over the Wi-Fi channels (6, 1, 11, then the
// rest; the dog's own access point is on channel 6) until the dog answers with a STATUS packet. Header: SEARCH CH n,
// then LINKED CH n and the distance the dog's ultrasonic sensor measures. If the dog is silent for 2.5 s it searches again.
// Control packets go out 20 times a second; the dog stops by itself when they stop (0.5 s).
//
// Optional /sdcard/robot.cfg keys used here: dog_mac (aim at one dog; normally leave out), speed (starting speed),
// roll_sign / pitch_sign / yaw_sign (flip a gyro axis). Packets: dog_packet_t in robot_link.h.
#include "app_dog.h"
#include "app_dog_internal.h"
#include "apps_hub.h"
#include "robot_link.h"
#include "qmi8658.h"
#include "nvs.h"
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

// ---- obstacle sensor ----
#define SENSOR_CLEAR_READINGS 2      // readings at or above the threshold in a row before "cleared" fires
#define NVS_NS               "dogapp"

static const uint8_t HOP_ORDER[13] = { 6, 1, 11, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13 };

#define G_OFF     DOG_GYRO_OFF
#define G_CALIB   DOG_GYRO_CALIB
#define G_RUN     DOG_GYRO_RUN
#define G_MISSING DOG_GYRO_MISSING

// ---- drive state (UI thread writes, tx task reads) ----
static volatile int8_t  s_thr = 0, s_steer = 0;
static volatile uint8_t s_cmd = 0;
static volatile uint8_t s_speed = 70;

static volatile bool    s_gyro_on = false;
static volatile bool    s_zero_req = false;
static volatile bool    s_steer_yaw = false;
static volatile int     s_gyro_state = G_OFF;
static volatile int8_t  s_g_pitch = 0, s_g_steer = 0;

// ---- gesture queue (any thread pushes, the tx task pops) ----
#define GQ_SIZE 8
static uint8_t s_gq[GQ_SIZE];
static uint8_t s_gq_head = 0, s_gq_cnt = 0;
static portMUX_TYPE s_gq_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t  s_gesture = DOG_G_NONE;
static volatile uint8_t  s_gseq = 0;
static volatile uint32_t s_gesture_until_ms = 0;

// ---- obstacle sensor settings and state ----
typedef struct {
    uint8_t thresh;
    uint8_t trip_act, trip_aud, clear_act, clear_aud;
} sensor_cfg_t;
static volatile sensor_cfg_t s_cfg = { DOG_SENSOR_TH_DEF, DOG_TA_SIT, DOG_AU_TONE, DOG_CA_STAND, DOG_AU_MUTE };
static volatile bool s_tripped = false;

// ---- link state (tx task writes, UI timer reads) ----
static volatile bool    s_linked = false;
static volatile uint8_t s_chan = 0;
static volatile uint8_t s_dog_dist = 255;       // cm, 255 = unknown
static volatile uint8_t s_dog_vol = 255;        // 0..100, 255 = unknown
static volatile uint8_t s_dog_flags = 0;
static uint8_t s_last_chan = 6;                 // survives closing the app: the next search starts here

static portMUX_TYPE s_rx_lock = portMUX_INITIALIZER_UNLOCKED;
static dog_packet_t s_rx_pkt;
static uint8_t s_rx_mac[6];
static bool s_rx_new = false;

static volatile bool s_open = false;
static volatile bool s_run = false;
static volatile bool s_section_req = false;     // BOOT click, consumed by the UI timer
static bool s_link_ok = false;                  // ESP-NOW started
static TaskHandle_t s_task = NULL;
static lv_timer_t *s_timer = NULL;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------- drive helpers
static void update_cmd(void) {
    if (s_thr > 0) s_cmd = 1;
    else if (s_thr < 0) s_cmd = 2;
    else if (s_steer < 0) s_cmd = 3;
    else if (s_steer > 0) s_cmd = 4;
    else s_cmd = 0;
}

static void stop_all(void) { s_thr = 0; s_steer = 0; update_cmd(); }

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

// ---------------------------------------------------------------- gesture queue
static bool gq_push(uint8_t id) {
    bool ok = false;
    portENTER_CRITICAL(&s_gq_lock);
    if (s_gq_cnt < GQ_SIZE) {
        s_gq[(s_gq_head + s_gq_cnt) % GQ_SIZE] = id;
        s_gq_cnt++;
        ok = true;
    }
    portEXIT_CRITICAL(&s_gq_lock);
    return ok;
}

static bool gq_pop(uint8_t *id) {
    bool ok = false;
    portENTER_CRITICAL(&s_gq_lock);
    if (s_gq_cnt > 0) {
        *id = s_gq[s_gq_head];
        s_gq_head = (uint8_t)((s_gq_head + 1) % GQ_SIZE);
        s_gq_cnt--;
        ok = true;
    }
    portEXIT_CRITICAL(&s_gq_lock);
    return ok;
}

static void gq_clear(void) {
    portENTER_CRITICAL(&s_gq_lock);
    s_gq_head = 0;
    s_gq_cnt = 0;
    portEXIT_CRITICAL(&s_gq_lock);
}

// tx task: start the next queued gesture once the previous one has been repeated for GESTURE_HOLD_MS.
// A new gseq makes the dog run it; the gesture id is repeated in the control packets because the radio is lossy.
static void gesture_dispatch(void) {
    if ((int32_t)(now_ms() - s_gesture_until_ms) < 0) return;
    uint8_t id;
    if (!gq_pop(&id)) return;
    s_gesture = id;
    s_gesture_until_ms = now_ms() + GESTURE_HOLD_MS;
    s_gseq = (uint8_t)(s_gseq + 1);                   // last: the dog runs the gesture when it sees a new counter
    ESP_LOGI(TAG, "[DBG] TX gesture %u (gseq %u)", (unsigned)id, (unsigned)s_gseq);
}

bool app_dog_send_gesture(uint8_t id) {
    if (id == DOG_G_NONE || id >= DOG_G_COUNT) return false;
    if (!s_open || !s_linked) {
        ESP_LOGW(TAG, "[DBG] gesture %u NOT sent: open=%d linked=%d", (unsigned)id, (int)s_open, (int)s_linked);
        return false;
    }
    bool ok = gq_push(id);
    ESP_LOGI(TAG, "[DBG] gesture %u %s", (unsigned)id, ok ? "queued" : "NOT queued (queue full)");
    return ok;
}

// ---------------------------------------------------------------- settings stored in flash
static void cfg_load(void) {
    sensor_cfg_t c = { DOG_SENSOR_TH_DEF, DOG_TA_SIT, DOG_AU_TONE, DOG_CA_STAND, DOG_AU_MUTE };
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        uint8_t v;
        if (nvs_get_u8(h, "th", &v) == ESP_OK && v >= DOG_SENSOR_TH_MIN && v <= DOG_SENSOR_TH_MAX) c.thresh = v;
        if (nvs_get_u8(h, "ta", &v) == ESP_OK && v < DOG_TA_COUNT) c.trip_act = v;
        if (nvs_get_u8(h, "tu", &v) == ESP_OK && v < DOG_AU_COUNT) c.trip_aud = v;
        if (nvs_get_u8(h, "ca", &v) == ESP_OK && v < DOG_CA_COUNT) c.clear_act = v;
        if (nvs_get_u8(h, "cu", &v) == ESP_OK && v < DOG_AU_COUNT) c.clear_aud = v;
        nvs_close(h);
    }
    s_cfg.thresh = c.thresh;
    s_cfg.trip_act = c.trip_act;
    s_cfg.trip_aud = c.trip_aud;
    s_cfg.clear_act = c.clear_act;
    s_cfg.clear_aud = c.clear_aud;
}

void app_dog_sensor_save(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "could not open NVS: sensor settings not saved");
        return;
    }
    nvs_set_u8(h, "th", s_cfg.thresh);
    nvs_set_u8(h, "ta", s_cfg.trip_act);
    nvs_set_u8(h, "tu", s_cfg.trip_aud);
    nvs_set_u8(h, "ca", s_cfg.clear_act);
    nvs_set_u8(h, "cu", s_cfg.clear_aud);
    nvs_commit(h);
    nvs_close(h);
}

void app_dog_sensor_set_threshold(uint8_t cm) {
    if (cm < DOG_SENSOR_TH_MIN) cm = DOG_SENSOR_TH_MIN;
    if (cm > DOG_SENSOR_TH_MAX) cm = DOG_SENSOR_TH_MAX;
    s_cfg.thresh = cm;
}

void app_dog_sensor_cycle(int which) {
    switch (which) {
        case DOG_SENS_TRIP_ACT:   s_cfg.trip_act  = (uint8_t)((s_cfg.trip_act + 1) % DOG_TA_COUNT); break;
        case DOG_SENS_TRIP_AUD:   s_cfg.trip_aud  = (uint8_t)((s_cfg.trip_aud + 1) % DOG_AU_COUNT); break;
        case DOG_SENS_CLEAR_ACT:  s_cfg.clear_act = (uint8_t)((s_cfg.clear_act + 1) % DOG_CA_COUNT); break;
        case DOG_SENS_CLEAR_AUD:  s_cfg.clear_aud = (uint8_t)((s_cfg.clear_aud + 1) % DOG_AU_COUNT); break;
        default: return;
    }
    app_dog_sensor_save();
}

// ---------------------------------------------------------------- obstacle sensor actions (tx task)
static void sensor_audio(uint8_t a) {
    if (a == DOG_AU_TONE) gq_push(DOG_G_BEEP);
    else if (a == DOG_AU_BARK) gq_push(DOG_G_BARK);
}

// True when the action drives or stops the dog, so gyro mode has to end first (the gyro would overwrite it).
static bool sensor_takes_over(bool trip) {
    return trip ? (s_cfg.trip_act != DOG_TA_NONE) : (s_cfg.clear_act == DOG_CA_FWD);
}

static void sensor_fire(bool trip) {
    if (trip) {
        ESP_LOGI(TAG, "obstacle TRIPPED: action %d, audio %d", (int)s_cfg.trip_act, (int)s_cfg.trip_aud);
        switch (s_cfg.trip_act) {
            case DOG_TA_SIT:  stop_all(); gq_push(DOG_G_SIT); break;
            case DOG_TA_STOP: stop_all(); break;
            case DOG_TA_BACK: s_steer = 0; s_thr = (int8_t)-s_speed; update_cmd(); break;
            default: break;
        }
        sensor_audio(s_cfg.trip_aud);
    } else {
        ESP_LOGI(TAG, "obstacle CLEARED: action %d, audio %d", (int)s_cfg.clear_act, (int)s_cfg.clear_aud);
        switch (s_cfg.clear_act) {
            case DOG_CA_STAND: stop_all(); gq_push(DOG_G_STAND); break;
            case DOG_CA_FWD:   s_steer = 0; s_thr = (int8_t)s_speed; update_cmd(); break;
            default: break;
        }
        sensor_audio(s_cfg.clear_aud);
    }
}

// ---------------------------------------------------------------- UI entry points (LVGL thread)
void app_dog_stop(void) {
    s_gyro_on = false;
    stop_all();
}

void app_dog_set_speed(uint8_t pct) {
    if (pct < 20) pct = 20;
    if (pct > 100) pct = 100;
    s_speed = pct;
    if (s_gyro_on) return;                            // the gyro recomputes throttle / steer from s_speed every loop
    if (s_thr > 0) s_thr = (int8_t)pct; else if (s_thr < 0) s_thr = (int8_t)-pct;
    if (s_steer > 0) s_steer = (int8_t)pct; else if (s_steer < 0) s_steer = (int8_t)-pct;
}

void app_dog_gyro_toggle(void) {
    bool on = !s_gyro_on;
    stop_all();
    s_zero_req = false;
    if (on) s_gyro_state = G_CALIB;                   // the task confirms / corrects this once the IMU is up
    s_gyro_on = on;
}

void app_dog_gyro_zero(void) {
    if (s_gyro_on) s_zero_req = true;
}

void app_dog_gyro_axis_toggle(void) {
    s_steer_yaw = !s_steer_yaw;
    if (s_gyro_on) { stop_all(); s_zero_req = true; } // new axis: re-centre so the dog does not lurch
}

void app_dog_get_view(dog_view_t *v) {
    v->link_ok    = s_link_ok;
    v->linked     = s_linked;
    v->gyro_on    = s_gyro_on;
    v->steer_yaw  = s_steer_yaw;
    v->tripped    = s_tripped;
    v->chan       = s_chan;
    v->dist       = s_dog_dist;
    v->vol        = s_dog_vol;
    v->flags      = s_dog_flags;
    v->speed      = s_speed;
    v->gyro_state = s_gyro_state;
    v->g_pitch    = s_g_pitch;
    v->g_steer    = s_g_steer;
    v->th         = s_cfg.thresh;
    v->trip_act   = s_cfg.trip_act;
    v->trip_aud   = s_cfg.trip_aud;
    v->clear_act  = s_cfg.clear_act;
    v->clear_aud  = s_cfg.clear_aud;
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
    bool tripped = false;                               // obstacle logic state
    int clear_cnt = 0;
    unsigned dbg_rx = 0;                                // [DBG] STATUS packets in the last second
    int64_t dbg_last = now_ms() * 1000LL;
    int dbg_flags = -1;                                 // [DBG] last flags seen, to print changes at once
    ESP_LOGI(TAG, "[DBG] dog task started");
    robot_link_set_channel(HOP_ORDER[hop_i]);
    s_chan = robot_link_channel();

    while (s_run) {
        int64_t now = esp_timer_get_time();

        // 1) STATUS from the dog
        dog_packet_t rp; uint8_t rmac[6]; bool have = false;
        bool fresh = false; uint8_t f_dist = 255, f_flags = 0;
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
                s_dog_vol = rp.vol;
                s_dog_flags = rp.flags;
                fresh = true; f_dist = rp.dist; f_flags = rp.flags;
                dbg_rx++;
                if ((int)rp.flags != dbg_flags) {
                    ESP_LOGI(TAG, "[DBG] STATUS flags changed: 0x%02x -> 0x%02x (sensor armed=%d, obstacle lock=%d) dist=%u cm",
                             (unsigned)(dbg_flags < 0 ? 0 : dbg_flags), (unsigned)rp.flags,
                             (int)((rp.flags & DOG_FLAG_SENSOR_ARMED) != 0), (int)((rp.flags & DOG_FLAG_SAFETY_LOCK) != 0),
                             (unsigned)rp.dist);
                    dbg_flags = rp.flags;
                }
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
            s_dog_vol = 255;
            s_dog_flags = 0;
        }
        if (!linked) {
            tripped = false; clear_cnt = 0; s_tripped = false;
            gq_clear();                                 // never run stale gestures after a reconnect
            s_gesture = DOG_G_NONE;
        }
        s_linked = linked;

        // 2b) obstacle sensor: only while the dog says it is armed
        int sens_ev = 0;                                // +1 tripped, -1 cleared in this loop
        if (fresh) {
            if (!(f_flags & DOG_FLAG_SENSOR_ARMED)) {
                tripped = false; clear_cnt = 0;
            } else if (f_dist != 255 && f_dist > 0) {
                if (f_dist < s_cfg.thresh) {
                    clear_cnt = 0;
                    if (!tripped) { tripped = true; sens_ev = 1; }
                } else if (tripped && ++clear_cnt >= SENSOR_CLEAR_READINGS) {
                    tripped = false; clear_cnt = 0; sens_ev = -1;
                }
            }
            s_tripped = tripped;
        }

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

        // 3b) run the obstacle action after the gyro block so it wins over the gyro in this loop
        if (sens_ev != 0) {
            bool trip = (sens_ev > 0);
            if (sensor_takes_over(trip) && s_gyro_on) {
                s_gyro_on = false;                      // end gyro mode, otherwise it walks the dog on next loop
                if (imu_ready) { qmi8658_deinit(); imu_ready = false; }
                s_gyro_state = G_OFF;
                s_g_pitch = s_g_steer = 0;
            }
            sensor_fire(trip);
        }

        // 4) searching: DISCOVER + channel hopping / linked: control packets, 20 per second
        if (!linked) {
            if (now - last_disc >= DISCOVER_EVERY_US) { send_discover(seq++); last_disc = now; }
            if (now - last_hop >= HOP_EVERY_US) {
                hop_i = (hop_i + 1) % 13;
                robot_link_set_channel(HOP_ORDER[hop_i]);
                last_hop = now;
            }
        } else {
            gesture_dispatch();
            if ((tick & 1) == 0) {
                uint8_t g = ((int32_t)(s_gesture_until_ms - now_ms()) > 0) ? s_gesture : DOG_G_NONE;
                send_ctrl(seq++, s_thr, s_steer, s_cmd, g);
            }
        }
        tick++;
        s_chan = robot_link_channel();
        if (now - dbg_last >= 1000000) {
            dbg_last = now;
            ESP_LOGI(TAG, "[DBG] %s ch=%d rx/s=%u dist=%u cm (255=no echo) flags=0x%02x armed=%d lock=%d vol=%u | watch: thresh=%u tripped=%d trip_act=%d trip_aud=%d | gyro=%d speed=%d queued=%u",
                     linked ? "LINKED" : "SEARCHING", (int)robot_link_channel(), dbg_rx, (unsigned)s_dog_dist, (unsigned)s_dog_flags,
                     (int)((s_dog_flags & DOG_FLAG_SENSOR_ARMED) != 0), (int)((s_dog_flags & DOG_FLAG_SAFETY_LOCK) != 0),
                     (unsigned)s_dog_vol, (unsigned)s_cfg.thresh, (int)tripped, (int)s_cfg.trip_act, (int)s_cfg.trip_aud,
                     (int)s_gyro_on, (int)s_speed, (unsigned)s_gq_cnt);
            dbg_rx = 0;
        }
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
    s_tripped = false;
    s_task = NULL;
    vTaskDelete(NULL);
}

// ---------------------------------------------------------------- app
static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    static unsigned div = 0;
    if (s_section_req) {
        s_section_req = false;
        app_dog_ui_next_section();
    }
    app_dog_ui_tick();
    if ((div++ % 3) != 0) return;
    app_dog_ui_refresh();
}

static void on_close(void) {
    ESP_LOGI(TAG, "[DBG] Dog app closed");
    s_open = false;
    s_gyro_on = false;
    stop_all();
    s_run = false;
    for (int i = 0; i < 40 && s_task != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));
    robot_link_close();
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    gq_clear();
    app_dog_ui_close();                               // the widgets themselves are deleted by the hub
}

bool app_dog_is_open(void) { return s_open; }

void app_dog_boot_click(void) {
    if (s_open) s_section_req = true;
}

void apps_open_dog(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("", lv_color_hex(0xF97316), on_close, true);
    if (!root) return;
    s_open = true;

    s_link_ok = (robot_link_open(ROBOT_DOG) == ESP_OK);
    if (!s_link_ok) ESP_LOGE(TAG, "ESP-NOW could not start");
    s_speed = robot_cfg()->speed;
    s_gyro_on = false; s_zero_req = false; s_steer_yaw = false; s_gyro_state = G_OFF;
    s_g_pitch = s_g_steer = 0;
    gq_clear();
    s_gesture = DOG_G_NONE; s_gesture_until_ms = now_ms(); s_gseq = 0;
    s_linked = false; s_dog_dist = 255; s_dog_vol = 255; s_dog_flags = 0; s_tripped = false;
    s_section_req = false;
    cfg_load();
    ESP_LOGI(TAG, "[DBG] Dog app opened: radio %s, sensor settings: thresh=%u cm, trip_act=%d trip_aud=%d clear_act=%d clear_aud=%d",
             s_link_ok ? "OK" : "FAILED", (unsigned)s_cfg.thresh, (int)s_cfg.trip_act, (int)s_cfg.trip_aud,
             (int)s_cfg.clear_act, (int)s_cfg.clear_aud);
    stop_all();
    if (s_link_ok) robot_link_set_rx_cb(on_rx);

    app_dog_ui_create(root);

    s_run = s_link_ok;
    if (s_link_ok) xTaskCreate(dog_task, "dog_tx", 5120, NULL, 5, &s_task);
    s_timer = lv_timer_create(ui_timer_cb, UI_TICK_MS, NULL);
    app_dog_ui_refresh();
}
