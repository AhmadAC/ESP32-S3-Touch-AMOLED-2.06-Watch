// File: Smartwatch_OS/main/app_dog.c
//
// Dog remote over ESP-NOW. It controls the robot dog (firmware: main/dog_espnow.cpp).
//
//   One scrolling screen (app_dog_ui.c), swipe up / down. Sections:
//     MOTION   STOP, Stand, Sit, Crawl, Leap, Stretch Dn, Stretch Bk, Step Fwd, Step Bwd (same buttons as the web app)
//     TRICKS   four waves, relax
//     SOUND    bark, beep, volume - / +
//     SENSOR   obstacle sensor on / off, live distance, safety halt threshold, tripped / cleared action and audio
//     SENSOR GPIO PINS  button in the SENSOR section: second page to read / change the dog's ultrasonic TRIG and ECHO
//              pins. SAVE TO DOG stores them in the dog's flash (NVS). BOOT or Back returns to the main page.
//     GYRO     speed slider, GYRO on / off, ZERO. GYRO: tilt the watch forward / back to walk forward / back and roll
//              to steer; hold the watch still for ~1 s while it calibrates. The AXIS button picks what steers:
//              ROLL, PITCH (then roll walks forward / back) or YAW.
//   BOOT button, single click: scroll to the next section (routed here by hardware_button.c).
//
// The dog alone plays the sensor sounds; the watch copies its sound choices and threshold to the dog (SENSOR_SET).
// Obstacle sensor. Like the web app, the watch does the thinking: the dog reports its ultrasonic distance and whether the
// sensor is armed in every STATUS packet. While armed, a reading below the threshold TRIPS (action + audio run once);
// two readings at or above the threshold in a row CLEAR it (action + audio run once). Tripped actions: Sit, Stop, Walk Back,
// None. Cleared actions: Stand Up, Walk Fwd, None. Audio: Test Tone (beep), Dog Bark, Mute. A tripped action other than
// None ends gyro mode first so the gyro cannot walk the dog on. The ENABLED / DISABLED button sends the dog's own
// "sensor on / off" toggle gesture and shows the armed flag the dog reports. The threshold and the four choices are
// kept in flash (NVS namespace "dogapp"). The dog's built-in safety halt uses the same threshold.
//
// Link: no pairing and no router. The app broadcasts DISCOVER while it hops over the Wi-Fi channels (6, 1, 11, then the
// rest; the dog's own access point is on channel 6) until the dog answers with a STATUS packet. Header: SEARCH CH n,
// then LINKED CH n and the distance the dog's ultrasonic sensor measures. If the dog is silent for 2.5 s it searches again.
// Control packets go out 20 times a second while moving, 5 while standing; the dog
// stops by itself when they stop (0.6 s). Battery: the screen dims after 15 s without a touch, and the app closes after
// 5 minutes without one (unless the dog is walking or gyro mode is on).
//
// Optional /sdcard/robot.cfg keys used here: dog_mac (aim at one dog; normally leave out), speed (starting speed),
// roll_sign / pitch_sign / yaw_sign (flip a gyro axis). Packets: dog_packet_t in robot_link.h.
#include "app_dog.h"
#include "app_dog_internal.h"
#include "apps_hub.h"
#include "display_brightness.h"
#include "hardware_button.h"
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

// ---- battery ----
#define CTRL_FAST_US         50000    // control packets while walking / gyro / gesture: 20 per second
#define CTRL_IDLE_US         200000   // standing still: 5 per second (keeps the link, the dog allows gaps up to 1 s)
#define CTRL_FAST_HOLD_US    1000000  // stay fast this long after the last movement so the STOP surely arrives
#define DIM_AFTER_MS         15000    // no touch for this long: dim the screen
#define DIM_PCT              8        // dimmed brightness, percent
#define CLOSE_AFTER_MS       300000   // no touch for 5 min, not walking, gyro off: close the app (radio off)

// ---- obstacle sensor ----
#define SENSOR_CLEAR_READINGS 2      // readings at or above the threshold in a row before "cleared" fires
#define NVS_NS               "dogapp"

// ---- sensor pins page ----
#define PINS_RESEND_US       300000  // the radio is lossy: repeat a request this often ...
#define PINS_MAX_TRIES       8       // ... and give up after this many
#define PINS_RELOAD_US       2000000 // pins still unknown after giving up: ask again after this long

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
static volatile uint8_t s_gyro_axis = 0;         // what steers: 0 roll, 1 pitch, 2 yaw (kept until reboot)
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

// ---- sensor pins (all guarded by s_rx_lock) ----
static bool    s_pins_page = false;          // page is on screen
static bool    s_pins_known = false;
static uint8_t s_pins_trig = 0, s_pins_echo = 0;            // what the dog uses
static uint8_t s_pins_want_trig = 0, s_pins_want_echo = 0;  // what SAVE asked for
static uint8_t s_pins_req = 0;               // DOG_PKT_PINS_GET / _SET being sent, 0 = none
static uint8_t s_pins_req_seq = 0;
static int     s_pins_tries = 0;
static int     s_pins_state = DOG_PINSTAT_LOADING;
static dog_pins_packet_t s_pins_rx;
static uint8_t s_pins_rx_mac[6];
static bool    s_pins_rx_new = false;

static portMUX_TYPE s_rx_lock = portMUX_INITIALIZER_UNLOCKED;

// ---- sensor sounds + threshold, copied to the dog ----
static volatile bool s_sync_req = false;     // something changed (or just linked): send again
static volatile int  s_sync_ack = -1;        // seq of the last SENSOR_ACK
static dog_packet_t s_rx_pkt;
static uint8_t s_rx_mac[6];
static bool s_rx_new = false;

static volatile bool s_open = false;
static volatile bool s_stop_req = false;      // STOP pressed: tx task sends the halt gesture next
static volatile bool s_run = false;
static volatile bool s_section_req = false;     // BOOT click, consumed by the UI timer
static bool s_link_ok = false;                  // ESP-NOW started
static TaskHandle_t s_task = NULL;
static lv_timer_t *s_timer = NULL;

static bool s_dimmed = false;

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
    if (s_stop_req) {                                 // STOP does not wait for the current gesture's hold time
        s_stop_req = false;
        s_gesture = DOG_G_RELAX;                      // the dog's "stop" action: ends any gait, even when safety locked
        s_gesture_until_ms = now_ms() + GESTURE_HOLD_MS;
        s_gseq = (uint8_t)(s_gseq + 1);
        return;
    }
    if ((int32_t)(now_ms() - s_gesture_until_ms) < 0) return;
    uint8_t id;
    if (!gq_pop(&id)) return;
    s_gesture = id;
    s_gesture_until_ms = now_ms() + GESTURE_HOLD_MS;
    s_gseq = (uint8_t)(s_gseq + 1);                   // last: the dog runs the gesture when it sees a new counter
}

bool app_dog_send_gesture(uint8_t id) {
    if (id == DOG_G_NONE || id >= DOG_G_COUNT) return false;
    if (!s_open || !s_linked) {
        return false;
    }
    return gq_push(id);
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
    s_sync_req = true;                          // the dog plays the sounds, so tell it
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
    } else {
        ESP_LOGI(TAG, "obstacle CLEARED: action %d, audio %d", (int)s_cfg.clear_act, (int)s_cfg.clear_aud);
        switch (s_cfg.clear_act) {
            case DOG_CA_STAND: stop_all(); gq_push(DOG_G_STAND); break;
            case DOG_CA_FWD:   s_steer = 0; s_thr = (int8_t)s_speed; update_cmd(); break;
            default: break;
        }
    }
}

// ---------------------------------------------------------------- UI entry points (LVGL thread)
void app_dog_stop(void) {
    s_gyro_on = false;
    stop_all();                                       // zero throttle only ends joystick / gyro driving
    gq_clear();                                       // nothing queued may run after STOP
    s_stop_req = true;                                // ends crawl and other actions the dog is running itself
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
    s_gyro_axis = (uint8_t)((s_gyro_axis + 1) % 3);
    if (s_gyro_on) { stop_all(); s_zero_req = true; } // new axis: re-centre so the dog does not lurch
}

// call with s_rx_lock held
static void pins_start_request(uint8_t type) {
    s_pins_req = type;
    s_pins_req_seq++;                        // late answers to an older request are ignored
    s_pins_tries = 0;
    s_pins_rx_new = false;
}

void app_dog_pins_open(void) {
    s_gyro_on = false;                       // no walking while the sensor is being re-wired
    stop_all();
    portENTER_CRITICAL(&s_rx_lock);
    s_pins_page = true;
    s_pins_known = false;
    s_pins_state = DOG_PINSTAT_LOADING;
    pins_start_request(DOG_PKT_PINS_GET);
    portEXIT_CRITICAL(&s_rx_lock);
}

void app_dog_pins_close(void) {
    portENTER_CRITICAL(&s_rx_lock);
    s_pins_page = false;
    if (s_pins_req == DOG_PKT_PINS_GET) s_pins_req = 0;     // a running SAVE is allowed to finish
    portEXIT_CRITICAL(&s_rx_lock);
}

bool app_dog_pins_save(uint8_t trig, uint8_t echo) {
    if (!s_open || !s_linked) return false;
    bool ok = false;
    portENTER_CRITICAL(&s_rx_lock);
    if (s_pins_known && s_pins_req == 0) {
        s_pins_want_trig = trig;
        s_pins_want_echo = echo;
        s_pins_state = DOG_PINSTAT_SAVING;
        pins_start_request(DOG_PKT_PINS_SET);
        ok = true;
    }
    portEXIT_CRITICAL(&s_rx_lock);
    return ok;
}

// tx task: handle the dog's answer, (re)send the pending request
static void pins_service(int64_t now, bool linked, const uint8_t *dog_mac) {
    static int64_t last_send = 0;
    dog_pins_packet_t p = { .magic = { 'W', 'D' } };
    bool send = false;

    portENTER_CRITICAL(&s_rx_lock);
    if (s_pins_rx_new) {
        s_pins_rx_new = false;
        if (linked && s_pins_req && s_pins_rx.seq == s_pins_req_seq && memcmp(s_pins_rx_mac, dog_mac, 6) == 0) {
            s_pins_trig = s_pins_rx.trig;
            s_pins_echo = s_pins_rx.echo;
            s_pins_known = true;
            switch (s_pins_rx.result) {
                case DOG_PINS_CURRENT:    s_pins_state = DOG_PINSTAT_READY;      break;
                case DOG_PINS_SAVED:      s_pins_state = DOG_PINSTAT_SAVED;      break;
                case DOG_PINS_BAD_GPIO:   s_pins_state = DOG_PINSTAT_BAD_GPIO;   break;
                case DOG_PINS_SAME:       s_pins_state = DOG_PINSTAT_SAME;       break;
                case DOG_PINS_USED_SERVO: s_pins_state = DOG_PINSTAT_USED_SERVO; break;
                case DOG_PINS_USED_AUDIO: s_pins_state = DOG_PINSTAT_USED_AUDIO; break;
                default:                  s_pins_state = DOG_PINSTAT_NVS_FAIL;   break;
            }
            s_pins_req = 0;
        }
    }
    if (s_pins_req == DOG_PKT_PINS_SET && !linked) {        // never send a stale SAVE after a reconnect
        s_pins_req = 0;
        s_pins_state = DOG_PINSTAT_NO_ANSWER;
    }
    if (s_pins_req && linked && (s_pins_tries == 0 || now - last_send >= PINS_RESEND_US)) {
        if (s_pins_tries >= PINS_MAX_TRIES) {
            s_pins_req = 0;
            s_pins_state = DOG_PINSTAT_NO_ANSWER;
        } else {
            s_pins_tries++;
            p.type = s_pins_req;
            p.seq = s_pins_req_seq;
            p.trig = s_pins_want_trig;
            p.echo = s_pins_want_echo;
            send = true;
        }
        last_send = now;
    } else if (!s_pins_req && linked && s_pins_page && !s_pins_known && now - last_send >= PINS_RELOAD_US) {
        pins_start_request(DOG_PKT_PINS_GET);
    }
    portEXIT_CRITICAL(&s_rx_lock);

    if (send) robot_link_send(&p, sizeof(p));
}

void app_dog_get_view(dog_view_t *v) {
    portENTER_CRITICAL(&s_rx_lock);
    v->pins_known = s_pins_known;
    v->pin_trig   = s_pins_trig;
    v->pin_echo   = s_pins_echo;
    v->pins_state = s_pins_state;
    portEXIT_CRITICAL(&s_rx_lock);
    v->link_ok    = s_link_ok;
    v->linked     = s_linked;
    v->gyro_on    = s_gyro_on;
    v->axis       = s_gyro_axis;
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
    if (len < 3 || data[0] != 'W' || data[1] != 'D') return;
    if (len == (int)sizeof(dog_sensor_packet_t) && data[2] == DOG_PKT_SENSOR_ACK) {
        s_sync_ack = data[3];
        return;
    }
    if (len == (int)sizeof(dog_pins_packet_t) && data[2] == DOG_PKT_PINS) {
        portENTER_CRITICAL(&s_rx_lock);
        memcpy(&s_pins_rx, data, sizeof(s_pins_rx));
        memcpy(s_pins_rx_mac, mac, 6);
        s_pins_rx_new = true;
        portEXIT_CRITICAL(&s_rx_lock);
        return;
    }
    if (len != (int)sizeof(dog_packet_t) || data[2] != DOG_PKT_STATUS) return;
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

// tx task: send the sensor settings until the dog confirms them
static void sync_service(int64_t now, bool linked) {
    static uint8_t seq = 0;
    static int tries = 0;
    static bool pending = false;
    static int64_t last_send = 0;
    if (s_sync_req) { s_sync_req = false; seq++; tries = 0; pending = true; s_sync_ack = -1; }
    if (pending && s_sync_ack == seq) pending = false;
    if (!pending || !linked || now - last_send < PINS_RESEND_US) return;
    if (tries++ >= PINS_MAX_TRIES) {
        pending = false;
        ESP_LOGW(TAG, "dog did not confirm the sensor settings (old dog firmware?)");
        return;
    }
    dog_sensor_packet_t p = { .magic = { 'W', 'D' }, .type = DOG_PKT_SENSOR_SET, .seq = seq,
                              .trip_aud = s_cfg.trip_aud, .clear_aud = s_cfg.clear_aud, .thresh = s_cfg.thresh };
    robot_link_send(&p, sizeof(p));
    last_send = now;
}

static void dog_task(void *arg) {
    (void)arg;
    uint8_t seq = 0;
    int64_t last_tx = 0, last_active = 0;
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
                s_sync_req = true;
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
                    float r  = (roll  - roll0)  * cfg->roll_sign;
                    float pt = (pitch - pitch0) * cfg->pitch_sign;
                    float yw = (yaw   - yaw0)   * cfg->yaw_sign;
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
        if (sens_ev != 0 && !s_pins_page) {         // no watch-side actions while the pins are being changed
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
            uint8_t g = ((int32_t)(s_gesture_until_ms - now_ms()) > 0) ? s_gesture : DOG_G_NONE;
            if (s_thr || s_steer || s_gyro_on || g != DOG_G_NONE) last_active = now;
            int64_t period = (now - last_active < CTRL_FAST_HOLD_US) ? CTRL_FAST_US : CTRL_IDLE_US;
            if (now - last_tx >= period - 5000) {       // 5 ms slack for scheduler jitter
                send_ctrl(seq++, s_thr, s_steer, s_cmd, g);
                last_tx = now;
            }
        }
        pins_service(now, linked, dog_mac);
        sync_service(now, linked);
        s_chan = robot_link_channel();
        bool busy = s_gyro_on || imu_ready || now - last_active < CTRL_FAST_HOLD_US;
        vTaskDelay(pdMS_TO_TICKS(busy ? 25 : 50));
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
// Dims the screen when it is not being touched and closes the app when it is forgotten. True = the app was closed.
static bool power_manage(void) {
    uint32_t idle = lv_display_get_inactive_time(lv_display_get_default());
    if (!is_screen_on) {
        s_dimmed = false;                             // switching the screen on restores the brightness
    } else {
        bool dim = idle >= DIM_AFTER_MS && brightness_get() > DIM_PCT;
        if (dim != s_dimmed) {
            brightness_preview(dim ? DIM_PCT : brightness_get());   // does not change the saved level
            s_dimmed = dim;
        }
    }
    if (idle >= CLOSE_AFTER_MS && !s_gyro_on && s_thr == 0 && s_steer == 0) {
        ESP_LOGI(TAG, "idle: closing the Dog app to save the battery");
        apps_close();                                 // sends STOP, switches the radio off
        return true;
    }
    return false;
}

static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    static unsigned div = 0;
    if (s_section_req) {
        s_section_req = false;
        lv_display_trigger_activity(lv_display_get_default());     // BOOT counts as use
        app_dog_ui_next_section();
    }
    if (power_manage()) return;
    app_dog_ui_tick();
    if ((div++ % 3) != 0) return;
    app_dog_ui_refresh();
}

static void on_close(void) {
    s_open = false;
    s_gyro_on = false;
    stop_all();
    if (s_dimmed && is_screen_on) brightness_preview(brightness_get());
    s_dimmed = false;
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
    s_gyro_on = false; s_zero_req = false; s_gyro_state = G_OFF;
    s_g_pitch = s_g_steer = 0;
    gq_clear();
    s_stop_req = false;
    s_gesture = DOG_G_NONE; s_gesture_until_ms = now_ms(); s_gseq = 0;
    s_linked = false; s_dog_dist = 255; s_dog_vol = 255; s_dog_flags = 0; s_tripped = false;
    s_section_req = false;
    s_dimmed = false;
    lv_display_trigger_activity(lv_display_get_default());
    s_pins_page = false; s_pins_known = false; s_pins_req = 0; s_pins_rx_new = false;
    s_pins_state = DOG_PINSTAT_LOADING;
    cfg_load();
    stop_all();
    if (s_link_ok) robot_link_set_rx_cb(on_rx);

    app_dog_ui_create(root);

    s_run = s_link_ok;
    if (s_link_ok) xTaskCreate(dog_task, "dog_tx", 5120, NULL, 5, &s_task);
    s_timer = lv_timer_create(ui_timer_cb, UI_TICK_MS, NULL);
    app_dog_ui_refresh();
}
