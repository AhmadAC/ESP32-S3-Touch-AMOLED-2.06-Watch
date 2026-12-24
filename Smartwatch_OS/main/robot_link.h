// File: Smartwatch_OS/main/robot_link.h
//
// ESP-NOW link to a robot hand / RC car, shared by the Hand and Car apps.
// Packets are tiny packed structs (see the receiver sketches in robot_receivers/).
// Settings live in an optional text file on the TF card: /sdcard/robot.cfg
//
//     channel=1                    # Wi-Fi channel both ends use (1..13)
//     car_mac=AA:BB:CC:DD:EE:FF    # receiver MAC; leave out = broadcast to every receiver on the channel
//     hand_mac=AA:BB:CC:DD:EE:FF
//     servo_mac=AA:BB:CC:DD:EE:FF  # servo receiver; leave out = auto-discover on the air (Servo app).
//                                  # The Servo app discovers by broadcast anyway and accepts the base (STA) MAC that
//                                  # esptool prints as well as the SoftAP MAC (base + 1) the ESP32-S3-Zero really uses.
//     dog_mac=AA:BB:CC:DD:EE:FF    # robot dog; leave out = auto-discover on the air (Dog app)
//     speed=70                     # starting speed of the car (20..100)
//     turn_throttle=0              # % of speed kept while LEFT/RIGHT is held (0 = pivot turn)
//     roll_sign=1  pitch_sign=1  yaw_sign=1     # set to -1 to flip an IMU axis
#ifndef ROBOT_LINK_H
#define ROBOT_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct __attribute__((packed)) {
    uint8_t magic[2];   // 'W','C'
    uint8_t seq;
    int8_t  throttle;   // -100 (back) .. +100 (forward), already scaled by speed
    int8_t  steer;      // -100 (left) .. +100 (right)
    uint8_t lights;     // 0 = off, 1 = on
    uint8_t cmd;        // 0 stop, 1 forward, 2 back, 3 left, 4 right (for simple on/off cars)
    uint8_t speed;      // 0..100
} car_packet_t;

typedef struct __attribute__((packed)) {
    uint8_t magic[2];   // 'W','H'
    uint8_t seq;
    uint8_t flags;      // bit0: IMU control active (roll/pitch/yaw valid)
    uint8_t finger[5];  // 0 = open .. 100 = closed: thumb, index, middle, ring, pinky
    int8_t  roll;       // degrees, -90..90, relative to the "ZERO" pose
    int8_t  pitch;
    int8_t  yaw;        // gyro-integrated, drifts slowly: press ZERO to re-centre
} hand_packet_t;

// Arm app (Robot Arm + Scissor Lift, see app_hand.c and robot_receivers/hand_receiver/hand_receiver.ino).
// The watch speaks the SAME plain-text command language as the web control centre (index.html), only the
// transport is ESP-NOW instead of BLE:
//   DISCOVER  watch -> broadcast   text "hello"      (sent while the watch hops over the Wi-Fi channels)
//   CMD       watch -> arm         one text command: "s1 90", "home", "offset s2 5", "cal_set 0 0 0 0", ...
//   REPLY     arm -> watch         one or more '\n' separated lines: "HELLO:arm", "STATUS:s1=90,...", "CAL:0,0,0,0",
//                                  "ACT:1=Home|...", "ACT_STATE:running=0,slot=0,loop=0", "AUTO_IDLE:0"
// header.channel in a REPLY is the Wi-Fi channel the arm is on. The frame is ARM_PKT_HDR + len bytes long.
#define ARM_PKT_DISCOVER   1
#define ARM_PKT_CMD        2
#define ARM_PKT_REPLY      3
#define ARM_PKT_MAX        200
#define ARM_PKT_HDR        6

typedef struct __attribute__((packed)) {
    uint8_t magic[2];   // 'W','A'
    uint8_t type;       // ARM_PKT_*
    uint8_t seq;
    uint8_t channel;    // REPLY: Wi-Fi channel the arm is on
    uint8_t len;        // number of valid bytes in data (0..ARM_PKT_MAX)
    char    data[ARM_PKT_MAX];
} arm_packet_t;

// Servo app. One 8-byte packet type for everything:
//   DISCOVER  watch -> broadcast   "is a servo receiver out there?"
//   CMD       watch -> servo       angle (if SERVO_CMD_ANGLE_VALID) + the GPIO the servo should drive
//   STATUS    servo -> watch       answer to DISCOVER, heartbeat and reply to CMD
#define SERVO_PKT_DISCOVER        1
#define SERVO_PKT_CMD             2
#define SERVO_PKT_STATUS          3
#define SERVO_CMD_ANGLE_VALID     0x01   // CMD flags: the angle field is a real target (user touched the UI)
#define SERVO_STATUS_GPIO_REJECTED 0x01  // STATUS flags: the requested GPIO was refused (invalid / in use)
// DC motor (Servo app, MOTOR screen). Same packet struct: type = SERVO_PKT_MOTOR, angle = speed 0..100,
// flags = SERVO_MOTOR_FWD or SERVO_MOTOR_REV (neither = stop). Sent every 100 ms while the MOTOR screen is open, so the
// receiver should stop the motor when no MOTOR packet arrives for ~600 ms (see robot_receivers/servo_motor_patch.cpp).
#define SERVO_PKT_MOTOR           4
// ServoCar app: drive_packet_t, same 'W','S' magic. Sent every 100 ms; the receiver stops the wheels after 600 ms of
// silence. STATUS flag SERVO_STATUS_DRIVE_OK tells the watch that the receiver understands it.
#define SERVO_PKT_DRIVE           5
#define SERVO_STATUS_DRIVE_OK     0x02
#define SERVO_STATUS_NO_WHEEL     0x04   // a wheel GPIO has no 360 servo on the receiver
typedef struct __attribute__((packed)) {
    uint8_t magic[2];
    uint8_t type;
    uint8_t seq;
    uint8_t gap_ms;                      // delay between servos
    struct __attribute__((packed)) { uint8_t gpio; uint8_t angle; } wheel[4];   // FL, FR, BL, BR; gpio 0 = none
} drive_packet_t;
#define SERVO_MOTOR_FWD           0x01
#define SERVO_MOTOR_REV           0x02

typedef struct __attribute__((packed)) {
    uint8_t magic[2];   // 'W','S'
    uint8_t type;       // SERVO_PKT_*
    uint8_t seq;
    uint8_t angle;      // 0..180 (CMD: target, STATUS: current)
    uint8_t gpio;       // 0..48  (CMD: pin the watch wants, STATUS: pin the servo is driving)
    uint8_t flags;
    uint8_t channel;    // STATUS: Wi-Fi channel the servo receiver is on
} servo_packet_t;

// Dog app (robot dog firmware: main/dog_espnow.cpp). Same discovery scheme as the Servo app:
//   DISCOVER  watch -> broadcast   "is a dog out there?" (sent while the watch hops over the Wi-Fi channels)
//   CTRL      watch -> dog         throttle / steer / speed (same meaning as the car) + gesture, 20 packets per second
//   STATUS    dog -> watch         answer to DISCOVER, then a heartbeat; carries the channel, distance and volume
#define DOG_PKT_DISCOVER        1
#define DOG_PKT_CTRL            2
#define DOG_PKT_STATUS          3
#define DOG_FLAG_SAFETY_LOCK    0x01   // STATUS flags: the obstacle sensor locked the dog
#define DOG_FLAG_SENSOR_ARMED   0x02   // STATUS flags: obstacle safety is armed

// Gestures (CTRL.gesture). The dog runs one once per new CTRL.gseq.
enum {
    DOG_G_NONE = 0,
    DOG_G_STAND, DOG_G_SIT, DOG_G_RELAX,
    DOG_G_CRAWL, DOG_G_LEAP, DOG_G_STEP_FWD, DOG_G_STEP_BACK,
    DOG_G_WAVE_L, DOG_G_WAVE_R, DOG_G_WAVE_BL, DOG_G_WAVE_BR,
    DOG_G_STRETCH_DOWN, DOG_G_STRETCH_BACK,
    DOG_G_BARK, DOG_G_BEEP, DOG_G_VOL_DOWN, DOG_G_VOL_UP,
    DOG_G_SENSOR_TOGGLE,
    DOG_G_COUNT
};

typedef struct __attribute__((packed)) {
    uint8_t magic[2];   // 'W','D'
    uint8_t type;       // DOG_PKT_*
    uint8_t seq;
    int8_t  throttle;   // CTRL: -100 (back) .. +100 (forward), already scaled by speed
    int8_t  steer;      // CTRL: -100 (left) .. +100 (right)
    uint8_t cmd;        // CTRL: 0 stop, 1 forward, 2 back, 3 left, 4 right
    uint8_t speed;      // CTRL: 0..100
    uint8_t gesture;    // CTRL: DOG_G_*, non-zero for ~350 ms after a gesture button press
    uint8_t gseq;       // CTRL: changes with every new gesture press
    uint8_t chan;       // STATUS: Wi-Fi channel the dog is on
    uint8_t dist;       // STATUS: ultrasonic distance in cm, 255 = unknown
    uint8_t vol;        // STATUS: speaker volume 0..100
    uint8_t flags;      // STATUS: DOG_FLAG_*
} dog_packet_t;

// Ultrasonic sensor GPIO pins (stored in the dog's NVS). Short dog_pins_packet_t, same 'W','D' magic.
//   PINS_GET  watch -> dog   "which pins do you use?"
//   PINS_SET  watch -> dog   "use and save these pins"
//   PINS      dog -> watch   pins the dog uses now + result; seq is copied from the request
#define DOG_PKT_PINS_GET        4
#define DOG_PKT_PINS_SET        5
#define DOG_PKT_PINS            6
enum {
    DOG_PINS_CURRENT = 0,   // answer to PINS_GET
    DOG_PINS_SAVED,
    DOG_PINS_BAD_GPIO,      // flash / PSRAM / USB / boot / mic pin, or no such GPIO
    DOG_PINS_SAME,          // TRIG and ECHO on one pin
    DOG_PINS_USED_SERVO,
    DOG_PINS_USED_AUDIO,
    DOG_PINS_NVS_FAIL,
};
typedef struct __attribute__((packed)) {
    uint8_t magic[2];   // 'W','D'
    uint8_t type;       // DOG_PKT_PINS*
    uint8_t seq;
    uint8_t trig;
    uint8_t echo;
    uint8_t result;     // PINS: DOG_PINS_*
} dog_pins_packet_t;

// Obstacle sensor sounds and threshold. The dog runs its own safety routine, so it has to know what the watch shows.
//   SENSOR_SET  watch -> dog   "use and save these"
//   SENSOR_ACK  dog -> watch   the same packet back (same seq) once stored
#define DOG_PKT_SENSOR_SET      7
#define DOG_PKT_SENSOR_ACK      8
typedef struct __attribute__((packed)) {
    uint8_t magic[2];   // 'W','D'
    uint8_t type;       // DOG_PKT_SENSOR_*
    uint8_t seq;
    uint8_t trip_aud;   // 0 test tone, 1 bark, 2 mute
    uint8_t clear_aud;
    uint8_t thresh;     // cm
} dog_sensor_packet_t;

typedef struct {
    uint8_t channel;
    uint8_t car_mac[6];
    uint8_t hand_mac[6];
    uint8_t servo_mac[6];
    uint8_t dog_mac[6];
    uint8_t speed;
    uint8_t turn_throttle;
    int8_t  roll_sign, pitch_sign, yaw_sign;
} robot_cfg_t;

typedef enum { ROBOT_CAR = 0, ROBOT_HAND = 1, ROBOT_SERVO = 2, ROBOT_DOG = 3 } robot_kind_t;

// Called from the Wi-Fi task for every received ESP-NOW frame: copy the data and return quickly.
typedef void (*robot_link_rx_cb_t)(const uint8_t *src_mac, const uint8_t *data, int len);

const robot_cfg_t *robot_cfg(void);                 // valid after robot_link_open()
esp_err_t robot_link_open(robot_kind_t kind);       // loads robot.cfg, claims the radio, starts ESP-NOW
void      robot_link_close(void);                   // stops ESP-NOW, gives the radio back to normal Wi-Fi
bool      robot_link_is_open(void);
esp_err_t robot_link_send(const void *pkt, size_t len);
bool      robot_link_tx_ok(void);                   // last esp_now_send() was accepted by the radio

// Link diagnostics (counted since robot_link_open). "acked" = the receiver acknowledged a unicast frame
// (broadcast frames are never acknowledged, they count as sent only).
esp_err_t robot_link_send_broadcast(const void *pkt, size_t len);   // always to FF:FF:FF:FF:FF:FF, whatever the peer is
void      robot_link_tx_stats(uint32_t *sent, uint32_t *failed);    // frames handed to the radio / unicast frames NOT acknowledged
uint32_t  robot_link_tx_fail_streak(void);                          // unicast frames in a row without an ACK (0 = last one was ACKed)

// Discovery helpers (Servo and Dog app)
void      robot_link_set_rx_cb(robot_link_rx_cb_t cb);
esp_err_t robot_link_set_peer(const uint8_t mac[6]);   // send to this MAC from now on; NULL = back to the configured / broadcast peer
esp_err_t robot_link_set_channel(uint8_t channel);     // hop the radio to another Wi-Fi channel (1..13)
uint8_t   robot_link_channel(void);                    // channel the radio is on now

#endif // ROBOT_LINK_H
