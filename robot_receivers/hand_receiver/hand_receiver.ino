// Robot hand receiver for the watch "Robot Hand" app (ESP-NOW). ESP32 Arduino core 2.x and 3.x.
// Needs the "ESP32Servo" library. 5 finger servos + 3 wrist servos (roll / pitch / yaw). Edit pins + angles below.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <ESP32Servo.h>

static const uint8_t CHANNEL = 1;          // must match "channel=" in /sdcard/robot.cfg on the watch

// ---- EDIT: wiring and calibration ----
static const int FINGER_PIN[5]   = { 13, 12, 14, 27, 26 };   // thumb, index, middle, ring, pinky
static const int FINGER_OPEN[5]  = {  10,  10,  10,  10,  10 };  // servo angle when the finger is open
static const int FINGER_CLOSED[5]= { 170, 170, 170, 170, 170 };  // servo angle when the finger is closed
static const int WRIST_PIN[3]    = { 25, 33, 32 };            // roll, pitch, yaw
static const int WRIST_CENTER[3] = { 90, 90, 90 };
static const float WRIST_GAIN    = 1.0f;                      // servo degrees per degree of watch tilt

struct __attribute__((packed)) HandPacket {
  uint8_t magic[2];   // 'W','H'
  uint8_t seq;
  uint8_t flags;      // bit0: IMU active
  uint8_t finger[5];  // 0 open .. 100 closed
  int8_t  roll, pitch, yaw;
};

Servo fingerServo[5], wristServo[3];
volatile HandPacket pkt;
volatile uint32_t lastPacketMs = 0;
float fingerPos[5] = { 0, 0, 0, 0, 0 };     // smoothed 0..100
float wristPos[3]  = { 0, 0, 0 };           // smoothed degrees

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len != sizeof(HandPacket) || data[0] != 'W' || data[1] != 'H') return;
  memcpy((void *)&pkt, data, sizeof(HandPacket));
  lastPacketMs = millis();
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 5; i++) { fingerServo[i].attach(FINGER_PIN[i]); fingerServo[i].write(FINGER_OPEN[i]); }
  for (int i = 0; i < 3; i++) { wristServo[i].attach(WRIST_PIN[i]);  wristServo[i].write(WRIST_CENTER[i]); }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init failed"); while (true) delay(1000); }
  esp_now_register_recv_cb(onRecv);
  Serial.print("Hand receiver ready. MAC: "); Serial.println(WiFi.macAddress());
}

void loop() {
  // No packets for 1 s: keep the last pose (change to "open the hand" if you prefer)
  if (millis() - lastPacketMs < 1000) {
    HandPacket p; memcpy(&p, (const void *)&pkt, sizeof(p));
    for (int i = 0; i < 5; i++) {
      fingerPos[i] += (p.finger[i] - fingerPos[i]) * 0.35f;            // smoothing
      int a = FINGER_OPEN[i] + (int)((FINGER_CLOSED[i] - FINGER_OPEN[i]) * fingerPos[i] / 100.0f);
      fingerServo[i].write(a);
    }
    float target[3] = { 0, 0, 0 };
    if (p.flags & 1) { target[0] = p.roll; target[1] = p.pitch; target[2] = p.yaw; }
    for (int i = 0; i < 3; i++) {
      wristPos[i] += (target[i] - wristPos[i]) * 0.3f;
      wristServo[i].write(constrain(WRIST_CENTER[i] + (int)(wristPos[i] * WRIST_GAIN), 0, 180));
    }
  }
  delay(20);
}
