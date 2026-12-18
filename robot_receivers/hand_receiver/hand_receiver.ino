// Robot Arm + Scissor Lift receiver for the watch "Arm" app (ESP-NOW). ESP32 Arduino core 2.x and 3.x, ESP32-S3 friendly.
// Needs the "ESP32Servo" library.
//
// The watch sends the SAME text commands as the web control centre (index.html), wrapped in an ESP-NOW frame:
//   frame = { 'W','A', type, seq, channel, len, data[len] }      type 1 DISCOVER, 2 CMD (watch -> arm), 3 REPLY (arm -> watch)
// So if you already run your own arm firmware you only have to add the small ESP-NOW hook (onRecv + sendReply below)
// and call your existing command handler with the text; this sketch is a complete, working reference instead.
//
// Commands understood (one per CMD frame):
//   s1 90 | s2 90 | s3 90 | s4 90      angle of claw / arm / shoulder / scissor lift
//   home | detach | stop | min | mid | max            (min/mid/max move the scissor lift to its saved end stops)
//   offset s2 5 | cal_set a b c d | cal_get           offset trim of the four motors (saved in flash by cal_set)
//   claw_range_set a b | range_set a b                saved end stops of the claw / scissor lift
//   claw_test v | scissor_test v                      move there ignoring the end stops (used while trimming)
//   autoidle on|off | move a b c d ms
//   action_run n | action_loop n | action_get | action_reset
//   status | pins
// Replies: STATUS:..., CAL:..., AUTO_IDLE:..., ACT:n=name|steps, ACT_STATE:..., HELLO:arm
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <ESP32Servo.h>
#include <Preferences.h>

static const uint8_t CHANNEL = 1;                      // first channel; the watch searches all of them and follows this one
static const int SERVO_PIN[4] = { 1, 38, 39, 12 };     // S1 claw, S2 arm, S3 shoulder, S4 scissor lift (same as the web app)
static const uint32_t IDLE_AFTER_MS = 3000;

#define ARM_HDR 6
#define ARM_MAX 200
struct __attribute__((packed)) ArmPacket {
  uint8_t magic[2]; uint8_t type, seq, channel, len; char data[ARM_MAX];
};

// ---------------- state ----------------
Servo servo[4];
bool attached[4] = { false, false, false, false };
float from[4] = { 90, 90, 90, 90 }, to[4] = { 90, 90, 90, 90 };   // moving from -> to
uint32_t t0[4] = { 0, 0, 0, 0 }, dur[4] = { 0, 0, 0, 0 };
int offset_[4] = { 0, 0, 0, 0 };
int cmin = 0, cmax = 180, smin = 0, smax = 180;
bool autoIdle = false;
uint32_t lastMotion = 0;
Preferences prefs;

// actions
struct Step { uint8_t s[4]; uint16_t move, wait; };
struct Action { const char *name; uint8_t n; Step st[8]; };
static const Action ACTIONS[8] = {
  { "Home", 1, { { {90,90,90,90}, 500, 0 } } },
  { "Open & Lift", 1, { { {90,60,170,180}, 400, 0 } } },
  { "Grab & Lower", 1, { { {90,120,20,0}, 400, 0 } } },
  { "Pick & Place", 7, { { {45,130,160,0}, 500, 200 }, { {45,130,25,0}, 400, 300 }, { {45,60,25,120}, 500, 200 },
                         { {135,60,25,120}, 600, 200 }, { {135,130,25,0}, 500, 200 }, { {135,130,160,0}, 400, 200 },
                         { {90,90,90,90}, 500, 0 } } },
  { "Wave", 6, { { {90,45,90,90}, 400, 100 }, { {45,45,150,150}, 300, 150 }, { {135,45,30,30}, 300, 150 },
                 { {45,45,150,150}, 300, 150 }, { {135,45,30,30}, 300, 150 }, { {90,90,90,90}, 400, 0 } } },
  { "Sweep", 3, { { {10,90,90,45}, 600, 200 }, { {170,90,90,135}, 800, 200 }, { {90,90,90,90}, 600, 0 } } },
  { "Rest", 1, { { {90,160,10,0}, 600, 0 } } },
  { "Nod", 4, { { {90,40,90,90}, 350, 150 }, { {90,110,90,120}, 350, 150 }, { {90,40,90,90}, 350, 150 }, { {90,90,90,90}, 400, 0 } } },
};
int actSlot = 0, actStep = 0;
bool actRunning = false, actLoop = false, actWaiting = false;
uint32_t actT = 0;

// ---------------- ESP-NOW plumbing ----------------
struct Rx { uint8_t mac[6]; uint8_t len; char txt[ARM_MAX + 1]; uint8_t type; };
volatile int rxW = 0, rxR = 0;
Rx rxq[6];
uint8_t lastMac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
uint8_t txSeq = 0;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  const uint8_t *mac = info->src_addr;
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len < ARM_HDR || data[0] != 'W' || data[1] != 'A') return;
  if (data[2] != 1 && data[2] != 2) return;
  int n = data[5];
  if (n > ARM_MAX || ARM_HDR + n != len) return;
  int next = (rxW + 1) % 6;
  if (next == rxR) return;                                   // queue full: drop
  Rx &r = rxq[rxW];
  memcpy(r.mac, mac, 6);
  r.type = data[2];
  r.len = n;
  memcpy(r.txt, data + ARM_HDR, n);
  r.txt[n] = 0;
  rxW = next;
}

void ensurePeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) return;
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, mac, 6);
  p.channel = 0;
  p.encrypt = false;
  esp_now_add_peer(&p);
}

void sendReply(const uint8_t *mac, const String &text) {
  ensurePeer(mac);
  int pos = 0, total = text.length();
  while (pos < total) {                                       // split on line boundaries, <= ARM_MAX bytes per frame
    int end = pos + ARM_MAX;
    if (end >= total) end = total;
    else { int nl = text.lastIndexOf('\n', end - 1); if (nl >= pos) end = nl + 1; }
    ArmPacket p;
    p.magic[0] = 'W'; p.magic[1] = 'A'; p.type = 3; p.seq = txSeq++;
    uint8_t ch; wifi_second_chan_t sc; esp_wifi_get_channel(&ch, &sc);
    p.channel = ch;
    p.len = end - pos;
    memcpy(p.data, text.c_str() + pos, p.len);
    esp_now_send(mac, (uint8_t *)&p, ARM_HDR + p.len);
    pos = end;
  }
}

// ---------------- servos ----------------
int limitFor(int j, int v) {
  if (j == 0) return constrain(v, cmin, cmax);
  if (j == 3) return constrain(v, smin, smax);
  return constrain(v, 0, 180);
}

float posOf(int j) {
  if (dur[j] == 0) return to[j];
  uint32_t el = millis() - t0[j];
  if (el >= dur[j]) return to[j];
  return from[j] + (to[j] - from[j]) * (float)el / (float)dur[j];
}

void attachIf(int j) {
  if (!attached[j]) { servo[j].attach(SERVO_PIN[j], 500, 2400); attached[j] = true; }
}

void detachAll() {
  for (int j = 0; j < 4; j++) if (attached[j]) { servo[j].detach(); attached[j] = false; }
}

void moveTo(int j, int v, uint32_t ms, bool clamp = true) {
  from[j] = posOf(j);
  to[j] = clamp ? limitFor(j, v) : constrain(v, 0, 180);
  t0[j] = millis();
  dur[j] = ms;
  attachIf(j);
  lastMotion = millis();
}

void writeOut() {
  for (int j = 0; j < 4; j++) {
    if (!attached[j]) continue;
    servo[j].write(constrain((int)lroundf(posOf(j)) + offset_[j], 0, 180));
  }
}

void stopMotion() {
  actRunning = false; actLoop = false;
  for (int j = 0; j < 4; j++) { from[j] = to[j] = posOf(j); dur[j] = 0; }
}

// ---------------- actions ----------------
void actionStart(int slot, bool loop) {
  if (slot < 1 || slot > 8) return;
  actSlot = slot; actStep = 0; actRunning = true; actLoop = loop; actWaiting = false;
  const Step &s = ACTIONS[slot - 1].st[0];
  for (int j = 0; j < 4; j++) moveTo(j, s.s[j], s.move);
  actT = millis();
}

void actionTick() {
  if (!actRunning) return;
  const Action &a = ACTIONS[actSlot - 1];
  const Step &s = a.st[actStep];
  uint32_t el = millis() - actT;
  lastMotion = millis();
  if (!actWaiting && el >= s.move) { actWaiting = true; actT = millis(); return; }
  if (actWaiting && el >= s.wait) {
    actWaiting = false;
    if (++actStep >= a.n) {
      if (actLoop) actStep = 0; else { actRunning = false; return; }
    }
    const Step &n = a.st[actStep];
    for (int j = 0; j < 4; j++) moveTo(j, n.s[j], n.move);
    actT = millis();
  }
}

// ---------------- persistence ----------------
void saveAll() {
  prefs.begin("arm", false);
  for (int j = 0; j < 4; j++) prefs.putInt(String("o") + (j + 1), offset_[j]);
  prefs.putInt("cmin", cmin); prefs.putInt("cmax", cmax);
  prefs.putInt("smin", smin); prefs.putInt("smax", smax);
  prefs.putBool("idle", autoIdle);
  prefs.end();
}

void loadAll() {
  prefs.begin("arm", true);
  for (int j = 0; j < 4; j++) offset_[j] = prefs.getInt((String("o") + (j + 1)).c_str(), 0);
  cmin = prefs.getInt("cmin", 0); cmax = prefs.getInt("cmax", 180);
  smin = prefs.getInt("smin", 0); smax = prefs.getInt("smax", 180);
  autoIdle = prefs.getBool("idle", false);
  prefs.end();
}

// ---------------- command handling ----------------
String statusLine() {
  String s = "STATUS:";
  for (int j = 0; j < 4; j++) s += "s" + String(j + 1) + "=" + String((int)lroundf(to[j])) + ",";
  for (int j = 0; j < 4; j++) s += "o" + String(j + 1) + "=" + String(offset_[j]) + ",";
  s += "min=" + String(smin) + ",max=" + String(smax) + ",cmin=" + String(cmin) + ",cmax=" + String(cmax) + ",";
  for (int j = 0; j < 4; j++) s += "en" + String(j + 1) + "=" + String(attached[j] ? 1 : 0) + ",";
  s += "idle=" + String(autoIdle ? 1 : 0) + ",run=" + String(actRunning ? 1 : 0) + ",act=" + String(actRunning ? actSlot : 0) +
       ",loop=" + String(actLoop ? 1 : 0) + ",mpuc=0\n";
  return s;
}

String actionLines() {
  String s;
  for (int i = 0; i < 8; i++) {
    s += "ACT:" + String(i + 1) + "=" + ACTIONS[i].name + "|";
    for (int k = 0; k < ACTIONS[i].n; k++) {
      const Step &t = ACTIONS[i].st[k];
      if (k) s += ";";
      s += String(t.s[0]) + "," + String(t.s[1]) + "," + String(t.s[2]) + "," + String(t.s[3]) + "," + String(t.move) + "," + String(t.wait);
    }
    s += "\n";
  }
  return s;
}

String handleCmd(const String &line) {
  String reply;
  String c = line; c.trim();
  int a[5] = { 0, 0, 0, 0, 0 };
  auto args = [&](int from_idx) {                              // numbers after the command word(s)
    int n = 0, pos = 0;
    for (int w = 0; w < from_idx; w++) { pos = c.indexOf(' ', pos); if (pos < 0) return 0; pos++; }
    while (pos < (int)c.length() && n < 5) {
      int sp = c.indexOf(' ', pos); if (sp < 0) sp = c.length();
      a[n++] = c.substring(pos, sp).toInt();
      pos = sp + 1;
    }
    return n;
  };

  if (c.length() >= 2 && c[0] == 's' && c[1] >= '1' && c[1] <= '4' && (c.length() == 2 || c[2] == ' ')) {
    int j = c[1] - '1';
    if (args(1) >= 1) { actRunning = false; moveTo(j, a[0], 0); }
  } else if (c == "home") {
    actRunning = false;
    for (int j = 0; j < 4; j++) moveTo(j, 90, 500);
  } else if (c == "detach") {
    stopMotion(); detachAll();
  } else if (c == "stop") {
    stopMotion();
    reply += "ACT_STATE:running=0,slot=0,loop=0\n";
  } else if (c == "min" || c == "mid" || c == "max") {
    actRunning = false;
    moveTo(3, c == "min" ? smin : (c == "max" ? smax : (smin + smax) / 2), 400);
  } else if (c.startsWith("offset ") && c.length() > 9) {
    int j = c[8] - '1';
    if (j >= 0 && j < 4 && args(2) >= 1) offset_[j] = constrain(a[0], -45, 45);
  } else if (c.startsWith("cal_set")) {
    if (args(1) >= 4) {
      for (int j = 0; j < 4; j++) offset_[j] = constrain(a[j], -45, 45);
      saveAll();
    }
    reply += "CAL:" + String(offset_[0]) + "," + String(offset_[1]) + "," + String(offset_[2]) + "," + String(offset_[3]) + "\n";
  } else if (c == "cal_get") {
    reply += "CAL:" + String(offset_[0]) + "," + String(offset_[1]) + "," + String(offset_[2]) + "," + String(offset_[3]) + "\n";
  } else if (c.startsWith("claw_range_set")) {
    if (args(1) >= 2) { cmin = constrain(a[0], 0, 179); cmax = constrain(a[1], cmin + 1, 180); saveAll(); }
  } else if (c.startsWith("range_set")) {
    if (args(1) >= 2) { smin = constrain(a[0], 0, 179); smax = constrain(a[1], smin + 1, 180); saveAll(); }
  } else if (c.startsWith("claw_test")) {
    if (args(1) >= 1) { actRunning = false; moveTo(0, a[0], 0, false); }
  } else if (c.startsWith("scissor_test")) {
    if (args(1) >= 1) { actRunning = false; moveTo(3, a[0], 0, false); }
  } else if (c.startsWith("autoidle")) {
    autoIdle = c.endsWith("on"); saveAll();
    reply += "AUTO_IDLE:" + String(autoIdle ? 1 : 0) + "\n";
  } else if (c.startsWith("move ")) {
    if (args(1) >= 5) { actRunning = false; for (int j = 0; j < 4; j++) moveTo(j, a[j], (uint32_t)constrain(a[4], 0, 10000)); }
  } else if (c.startsWith("action_run")) {
    if (args(1) >= 1) { actionStart(a[0], false); reply += "ACT_STATE:running=1,slot=" + String(a[0]) + ",loop=0\n"; }
  } else if (c.startsWith("action_loop")) {
    if (args(1) >= 1) { actionStart(a[0], true); reply += "ACT_STATE:running=1,slot=" + String(a[0]) + ",loop=1\n"; }
  } else if (c == "action_get") {
    reply += actionLines();
  } else if (c == "action_reset") {
    // actions are built in: nothing to reset
  } else if (c == "status" || c == "pins") {
    // status is appended below
  }
  reply += statusLine();
  return reply;
}

void setup() {
  Serial.begin(115200);
  loadAll();
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init failed"); while (true) delay(1000); }
  esp_now_register_recv_cb(onRecv);
  Serial.print("Arm receiver ready on channel "); Serial.print(CHANNEL);
  Serial.print(", MAC "); Serial.println(WiFi.macAddress());
  lastMotion = millis();
}

void loop() {
  while (rxR != rxW) {
    Rx r = rxq[rxR];
    rxR = (rxR + 1) % 6;
    memcpy(lastMac, r.mac, 6);
    if (r.type == 1) {                                           // DISCOVER: answer so the watch links by itself
      sendReply(r.mac, String("HELLO:arm\n") + statusLine());
    } else {
      String text = String(r.txt);
      int p = 0;
      String reply;
      while (p <= (int)text.length()) {                          // allow several lines per frame
        int nl = text.indexOf('\n', p); if (nl < 0) nl = text.length();
        String one = text.substring(p, nl);
        if (one.length()) reply += handleCmd(one);
        p = nl + 1;
      }
      sendReply(r.mac, reply);
    }
  }
  actionTick();
  writeOut();
  if (autoIdle && !actRunning && millis() - lastMotion > IDLE_AFTER_MS) {
    bool moving = false;
    for (int j = 0; j < 4; j++) if (dur[j] && millis() - t0[j] < dur[j]) moving = true;
    if (!moving) detachAll();
  }
  delay(10);
}
