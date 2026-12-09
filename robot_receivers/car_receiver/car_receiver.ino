// Car receiver for the watch "Car" app (ESP-NOW). ESP32 Arduino core 2.x and 3.x.
// Edit the pins for your motor driver (written for an L298N / TB6612-style driver: 2 direction pins + 1 PWM pin per side).
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

static const uint8_t CHANNEL = 1;          // must match "channel=" in /sdcard/robot.cfg on the watch (default 1)

// ---- EDIT: your wiring ----
static const int L_IN1 = 25, L_IN2 = 26, L_EN = 27;   // left motor
static const int R_IN1 = 32, R_IN2 = 33, R_EN = 14;   // right motor
static const int PIN_LIGHTS = 2;                       // headlights (via transistor / MOSFET)

struct __attribute__((packed)) CarPacket {
  uint8_t magic[2];   // 'W','C'
  uint8_t seq;
  int8_t  throttle;   // -100..100
  int8_t  steer;      // -100 left .. 100 right
  uint8_t lights;     // 0/1
  uint8_t cmd;        // 0 stop 1 fwd 2 back 3 left 4 right
  uint8_t speed;      // 0..100
};

volatile CarPacket pkt;
volatile uint32_t lastPacketMs = 0;
volatile bool fresh = false;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len != sizeof(CarPacket) || data[0] != 'W' || data[1] != 'C') return;
  memcpy((void *)&pkt, data, sizeof(CarPacket));
  lastPacketMs = millis();
  fresh = true;
}

void setMotor(int in1, int in2, int en, int value) {   // value -100..100
  value = constrain(value, -100, 100);
  digitalWrite(in1, value > 0);
  digitalWrite(in2, value < 0);
  analogWrite(en, abs(value) * 255 / 100);
}

void drive(int throttle, int steer) {
  // "arcade" mixing: forward + steer, or a pivot turn when throttle is 0
  setMotor(L_IN1, L_IN2, L_EN, throttle + steer);
  setMotor(R_IN1, R_IN2, R_EN, throttle - steer);
}

void setup() {
  Serial.begin(115200);
  int outs[] = { L_IN1, L_IN2, L_EN, R_IN1, R_IN2, R_EN, PIN_LIGHTS };
  for (int p : outs) pinMode(p, OUTPUT);
  drive(0, 0);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init failed"); while (true) delay(1000); }
  esp_now_register_recv_cb(onRecv);
  Serial.print("Car receiver ready. MAC: "); Serial.println(WiFi.macAddress());   // put this in car_mac= on the watch (optional)
}

void loop() {
  if (millis() - lastPacketMs > 500) {          // FAILSAFE: no packets for 0.5 s -> stop
    drive(0, 0);
  } else if (fresh) {
    fresh = false;
    drive(pkt.throttle, pkt.steer);
    digitalWrite(PIN_LIGHTS, pkt.lights ? HIGH : LOW);
  }
  delay(5);
}
