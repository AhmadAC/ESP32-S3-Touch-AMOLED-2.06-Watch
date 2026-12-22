// File: Smartwatch_OS/main/app_hand.c
//
// Robot Arm + Scissor Lift remote over ESP-NOW. It is the watch version of the web "Arm & Scissor Mission Control"
// (index.html) and speaks the same text command language, only over ESP-NOW instead of BLE.
//
//   * Connects to the arm automatically: the app broadcasts a DISCOVER frame and hops through the Wi-Fi channels
//     (robot.cfg `channel=` first, then 1, 6, 11, then the rest) until the arm answers. Once linked it follows the
//     channel the arm reports. No STATUS for 2.5 s = link lost = it starts searching again by itself.
//     hand_mac= in /sdcard/robot.cfg is optional (a base MAC, or +1 / +2 / +3 of it, is accepted).
//   * Five pages (tab row at the top). Joint names as built: S1 = WRIST, S2 = ARM (the shoulder lever), S3 = CLAW, S4 = scissor lift.
//       ARM    S1 wrist, S2 arm, S3 claw sliders (+/- buttons, hold for +-5) and claw Close / Mid / Open (drive S3)
//       LIFT   S4 scissor lift height 0..100 % (slider, +-1 / +-10 %) and Min / Mid / Max.
//              The lift is wired the other way round: height 0 % (MIN) = the saved MAX angle, 100 % (MAX) = the saved MIN angle.
//       GYRO   the watch IMU (QMI8658) drives the joints: ROLL -> S2 arm, PITCH -> S3 claw, YAW -> S1 wrist.
//              GYRO on/off, ZERO, INVERT (flips every gyro axis, remembered), per-axis ON and INV, sensitivity.
//              AXIS cycles ROLL only -> PITCH only -> YAW only -> ALL (shows MIX for any other ON combination).
//       ACT    the arm's programmable actions 1..8: tap to run (RUN) or repeat (LOOP), SYNC, AUTO-IDLE toggle
//       PRESET watch-side motion sequences (see PRESETS below), e.g. P&T = Pick & Throw. They are played by the tx task
//              as timed ramps of s1/s2/s3 commands, so they work with the stock receiver firmware.
//   * Only ONE page is kept in RAM at a time (the page you leave is freed before the next one is built): the internal
//     RAM is too full to keep every page, and a page that could not be built used to make its tab do nothing.
//   * HOME / IDLE / STOP are always visible. STOP also switches GYRO off and stops any running action / preset.
//   * The watch never moves the arm just by connecting: sliders follow what the arm reports until you touch one.
// Packets: see arm_packet_t in robot_link.h. Receiver: robot_receivers/hand_receiver/hand_receiver.ino.
#include "apps_hub.h"
#include "robot_link.h"
#include "task_util.h"
#include "esp_heap_caps.h"
#include "qmi8658.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "APP_ARM";

#define NVS_NS               "smartwatch"
#define LINK_TIMEOUT_US      2500000
#define DISCOVER_EVERY_US    100000
#define DWELL_FAST_US        700000
#define DWELL_SLOW_US        250000
#define BCAST_AFTER_FAILS    8
#define BCAST_PROBE_US       2000000
#define POLL_EVERY_US        1500000      // "status" request: arm state + keep-alive
#define RAD2DEG              57.29578f
#define GYRO_CALIB_SAMPLES   40
#define GYRO_MAX_READ_FAILS  8
#define GYRO_MAX_STEP_DEG    4            // fastest the gyro may move a joint: degrees per 20 ms loop (~200 deg/s)
#define ROLL_HOLD_BELOW_G    0.35f        // forearm near vertical (within ~20 deg): roll cannot be measured, hold it
#define ROLL_RESUME_ABOVE_G  0.45f
#define EDIT_HOLD_MS         800          // after the user touched something the arm's STATUS does not overwrite it

enum { PG_ARM = 0, PG_LIFT, PG_GYRO, PG_ACT, PG_PRE, PG_N };
enum { R_S1 = 0, R_S2, R_S3, R_LIFT, R_O1, R_O2, R_O3, R_O4, R_CMIN, R_CMAX, R_SMIN, R_SMAX, R_GAIN, R_N };
// Commands that may change many times a second are coalesced: only the newest text of each slot is sent.
enum { SL_S1 = 0, SL_S2, SL_S3, SL_S4, SL_O1, SL_O2, SL_O3, SL_O4, SL_TEST, SL_N };
enum { G_OFF = 0, G_CALIB = 1, G_RUN = 2, G_MISSING = 3 };

// ---- model (written by the UI thread, the tx task and the STATUS parser; plain ints, last writer wins) ----
static volatile int s_ang[4] = { 90, 90, 90, 90 };     // S1 claw, S2 arm, S3 shoulder, S4 scissor (shown / commanded)
static volatile int s_off[4] = { 0, 0, 0, 0 };         // offset trim, -45..45
static volatile int s_cmin = 0, s_cmax = 180;          // claw end stops
static volatile int s_smin = 0, s_smax = 180;          // scissor end stops
static volatile int s_gain20 = 40;                     // sensitivity in 0.05 steps (40 = 2.00x)
static volatile bool s_idle_on = false;                // auto-idle (arm relaxes after 3 s)
static volatile int s_act_running = 0, s_act_slot = 0, s_act_looping = 0;
static char s_act_name[8][20];
static volatile bool s_act_names_dirty = true;
static volatile bool s_act_loop_mode = false;          // ACT page: tap = LOOP instead of RUN
static volatile bool s_got_status = false;
static volatile uint32_t s_edit_ms[R_N];               // row last touched by the user
static volatile uint32_t s_ang_ms[4];                  // joint last commanded by the user / gyro

// ---- presets ----
// Joint numbers as used by joint_set(): 0 = S1 wrist, 1 = S2 arm / shoulder, 2 = S3 claw.
#define J_WRIST      0
#define J_SHOULDER   1
#define J_CLAW       2
static volatile int  s_pre_req = 0;                    // UI -> tx task: start preset n (1-based), 0 = none
static volatile bool s_pre_cancel = false;             // UI -> tx task: stop the running preset where it is
static volatile int  s_pre_run = 0;                    // tx task -> UI: preset running (1-based), 0 = none
static volatile int  s_pre_step = 0;                   // tx task -> UI: step being played (1-based)
// Which end of the travel is which. If a preset moves the wrong way, flip it on the PRESET page (remembered).
static volatile bool s_sh_down180 = true;              // shoulder DOWN = 180 deg (false: DOWN = 0 deg); BACK is the other end
static volatile bool s_cl_open180 = true;              // claw OPEN = 180 deg (false: OPEN = 0 deg); CLOSED is the other end

// ---- gyro ----
static volatile bool s_gyro_on = false;
static volatile bool s_gyro_zero_req = false;
static volatile bool s_invert = false;                 // INVERT: flip every gyro axis
static volatile uint8_t s_ax_en = 0x03;                // bit0 roll, bit1 pitch, bit2 yaw
static volatile uint8_t s_ax_inv = 0;
static volatile int s_anchor_ver = 0;                  // bumped when invert / axis settings change: re-anchor, no lurch
static volatile int s_gyro_state = G_OFF;
static volatile int s_gyro_delta[3] = { 0, 0, 0 };
static const int AX_JOINT[3] = { 1, 2, 0 };            // roll -> S2, pitch -> S3, yaw -> S1

// ---- link state ----
static volatile int s_state = 0;                       // 0 searching, 1 linked
static volatile uint8_t s_chan = 1;
static uint8_t s_arm_mac[6];
static volatile uint32_t s_rx_total = 0;
static volatile bool s_bcast = false;
static volatile bool s_run = false;
static volatile bool s_link_ok = false;
static TaskHandle_t s_task = NULL;
static bool s_built[PG_N];                             // pages are built the first time they are shown (saves internal RAM)
static const char *s_fail_msg = "";
#define LOW_DMA_BYTES        4096                      // below this the SD card / Wi-Fi can no longer allocate: shut the link down instead of crashing
#define ARM_TASK_STACK       5120

static void heap_log(const char *where) {
    ESP_LOGI(TAG, "[heap] %s: internal free %u (largest %u, DMA largest %u) | PSRAM free %u", where,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

// ---- outgoing commands ----
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static char s_slot[SL_N][40];
static bool s_slot_dirty[SL_N];
#define Q_N 12
static char s_q[Q_N][48];
static int s_q_r = 0, s_q_w = 0;

// ---- incoming frames (Wi-Fi task -> tx task) ----
typedef struct { uint8_t mac[6]; uint8_t chan; uint8_t len; char data[ARM_PKT_MAX + 1]; } rx_item_t;
#define RX_N 8
static rx_item_t s_rx[RX_N];
static int s_rx_r = 0, s_rx_w = 0;

// ---- UI ----
typedef struct { lv_obj_t *sl, *val, *name; } row_ui_t;
static row_ui_t s_row[R_N];
static lv_obj_t *s_page[PG_N], *s_tab[PG_N];
static int s_cur_page = PG_ARM;
static lv_timer_t *s_timer = NULL;
static lv_obj_t *s_search_panel, *s_search_lbl;
static lv_obj_t *s_gyro_btn, *s_gyro_lbl, *s_inv_btn, *s_inv_lbl, *s_gyro_info;
static lv_obj_t *s_axis_lbl;
static lv_obj_t *s_ax_lbl[3], *s_ax_en_btn[3], *s_ax_en_lbl[3], *s_ax_inv_btn[3], *s_ax_inv_lbl[3];
static lv_obj_t *s_act_btn[8], *s_act_btn_lbl[8], *s_mode_btn, *s_mode_lbl, *s_idle_btn, *s_idle_lbl;
static lv_obj_t *s_lift_info;
static lv_obj_t *s_pre_btn[4], *s_pre_info, *s_sh_btn, *s_sh_lbl, *s_cl_btn, *s_cl_lbl;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ---------------------------------------------------------------- settings (NVS)
static void prefs_load(void) {
    nvs_handle_t h;
    uint8_t v;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_u8(h, "arm_inv", &v) == ESP_OK) s_invert = (v != 0);
    if (nvs_get_u8(h, "arm_axen", &v) == ESP_OK) s_ax_en = v & 7;
    if (nvs_get_u8(h, "arm_axinv", &v) == ESP_OK) s_ax_inv = v & 7;
    if (nvs_get_u8(h, "arm_gain", &v) == ESP_OK) s_gain20 = clampi(v, 10, 80);
    if (nvs_get_u8(h, "arm_shdn", &v) == ESP_OK) s_sh_down180 = (v != 0);
    if (nvs_get_u8(h, "arm_clop", &v) == ESP_OK) s_cl_open180 = (v != 0);
    nvs_close(h);
}

static void prefs_save(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "arm_inv", s_invert ? 1 : 0);
    nvs_set_u8(h, "arm_axen", s_ax_en);
    nvs_set_u8(h, "arm_axinv", s_ax_inv);
    nvs_set_u8(h, "arm_gain", (uint8_t)s_gain20);
    nvs_set_u8(h, "arm_shdn", s_sh_down180 ? 1 : 0);
    nvs_set_u8(h, "arm_clop", s_cl_open180 ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

// ---------------------------------------------------------------- command queue
static void cmd_slot(int slot, const char *fmt, ...) {
    char tmp[40];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    portENTER_CRITICAL(&s_lock);
    strcpy(s_slot[slot], tmp);
    s_slot_dirty[slot] = true;
    portEXIT_CRITICAL(&s_lock);
}

static void slot_resend(int slot) {           // the radio is lossy: send the final value of a drag once more
    portENTER_CRITICAL(&s_lock);
    if (s_slot[slot][0]) s_slot_dirty[slot] = true;
    portEXIT_CRITICAL(&s_lock);
}

static void cmd_once(const char *fmt, ...) {
    char tmp[48];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    portENTER_CRITICAL(&s_lock);
    int n = (s_q_w + 1) % Q_N;
    if (n != s_q_r) { strcpy(s_q[s_q_w], tmp); s_q_w = n; }       // full: drop the new one
    portEXIT_CRITICAL(&s_lock);
}

static bool pop_once(char *out) {
    bool ok = false;
    portENTER_CRITICAL(&s_lock);
    if (s_q_r != s_q_w) { strcpy(out, s_q[s_q_r]); s_q_r = (s_q_r + 1) % Q_N; ok = true; }
    portEXIT_CRITICAL(&s_lock);
    return ok;
}

static bool pop_slot(char *out, int *rr) {
    bool ok = false;
    portENTER_CRITICAL(&s_lock);
    for (int k = 0; k < SL_N && !ok; k++) {
        int i = (*rr + k) % SL_N;
        if (s_slot_dirty[i]) { strcpy(out, s_slot[i]); s_slot_dirty[i] = false; *rr = (i + 1) % SL_N; ok = true; }
    }
    portEXIT_CRITICAL(&s_lock);
    return ok;
}

static void queue_clear(void) {
    portENTER_CRITICAL(&s_lock);
    s_q_r = s_q_w = 0;
    memset(s_slot_dirty, 0, sizeof(s_slot_dirty));
    memset(s_slot, 0, sizeof(s_slot));
    portEXIT_CRITICAL(&s_lock);
}

// ---------------------------------------------------------------- radio
static void on_rx(const uint8_t *mac, const uint8_t *data, int len) {
    if (len < ARM_PKT_HDR || data[0] != 'W' || data[1] != 'A' || data[2] != ARM_PKT_REPLY) return;
    int n = data[5];
    if (n > ARM_PKT_MAX || ARM_PKT_HDR + n != len) return;
    s_rx_total++;
    portENTER_CRITICAL(&s_lock);
    rx_item_t *it = &s_rx[s_rx_w];
    memcpy(it->mac, mac, 6);
    it->chan = data[4];
    it->len = (uint8_t)n;
    memcpy(it->data, data + ARM_PKT_HDR, n);
    it->data[n] = 0;
    s_rx_w = (s_rx_w + 1) % RX_N;
    if (s_rx_w == s_rx_r) s_rx_r = (s_rx_r + 1) % RX_N;            // overflow: drop the oldest
    portEXIT_CRITICAL(&s_lock);
}

static bool rx_pop(rx_item_t *out) {
    bool ok = false;
    portENTER_CRITICAL(&s_lock);
    if (s_rx_r != s_rx_w) { *out = s_rx[s_rx_r]; s_rx_r = (s_rx_r + 1) % RX_N; ok = true; }
    portEXIT_CRITICAL(&s_lock);
    return ok;
}

static void send_text(uint8_t type, uint8_t seq, const char *txt, bool bcast) {
    arm_packet_t p;
    memset(&p, 0, sizeof(p));
    p.magic[0] = 'W'; p.magic[1] = 'A';
    p.type = type; p.seq = seq;
    size_t n = strlen(txt);
    if (n > ARM_PKT_MAX) n = ARM_PKT_MAX;
    memcpy(p.data, txt, n);
    p.len = (uint8_t)n;
    size_t total = ARM_PKT_HDR + n;
    if (type == ARM_PKT_DISCOVER || bcast) robot_link_send_broadcast(&p, total);
    else robot_link_send(&p, total);
}

// Search order of Wi-Fi channels: the configured one, then 1, 6, 11, then everything else.
static uint8_t s_hop[13];
static int s_hop_n = 0, s_hop_fast = 0;

static void hop_build(uint8_t first) {
    bool used[14] = { false };
    const uint8_t pri[4] = { first, 1, 6, 11 };
    int n = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t c = pri[i];
        if (c >= 1 && c <= 13 && !used[c]) { used[c] = true; s_hop[n++] = c; }
    }
    s_hop_fast = n;
    for (uint8_t c = 1; c <= 13; c++) if (!used[c]) s_hop[n++] = c;
    s_hop_n = n;
}

// hand_mac= in robot.cfg: no entry = the first arm that answers. A SoftAP receiver answers from base MAC + 1, so the
// last byte may differ by up to 3.
static bool mac_wanted(const uint8_t *mac) {
    static const uint8_t any[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    const uint8_t *want = robot_cfg()->hand_mac;
    if (memcmp(want, any, 6) == 0) return true;
    if (memcmp(want, mac, 5) != 0) return false;
    int d = (int)mac[5] - (int)want[5];
    return d >= -3 && d <= 3;
}

// ---------------------------------------------------------------- reply parsing
static bool get_key(const char *line, const char *key, int *out) {
    size_t kl = strlen(key);
    const char *p = line;
    while ((p = strstr(p, key)) != NULL) {
        bool start_ok = (p == line) || !(isalnum((unsigned char)p[-1]) || p[-1] == '_');
        if (start_ok && p[kl] == '=') { *out = atoi(p + kl + 1); return true; }
        p += kl;
    }
    return false;
}

static bool user_idle(int j) { return (now_ms() - s_ang_ms[j]) > EDIT_HOLD_MS && !s_gyro_on; }
static bool row_idle(int r) { return (now_ms() - s_edit_ms[r]) > EDIT_HOLD_MS; }

static void parse_line(const char *line) {
    int v;
    if (!strncmp(line, "STATUS:", 7)) {
        static const char *ak[4] = { "s1", "s2", "s3", "s4" };
        static const char *ok[4] = { "o1", "o2", "o3", "o4" };
        for (int j = 0; j < 4; j++) {
            if (get_key(line, ak[j], &v) && user_idle(j)) s_ang[j] = clampi(v, 0, 180);
            if (get_key(line, ok[j], &v) && row_idle(R_O1 + j)) s_off[j] = clampi(v, -45, 45);
        }
        if (get_key(line, "cmin", &v) && row_idle(R_CMIN)) s_cmin = clampi(v, 0, 179);
        if (get_key(line, "cmax", &v) && row_idle(R_CMAX)) s_cmax = clampi(v, 1, 180);
        if (get_key(line, "min", &v) && row_idle(R_SMIN)) s_smin = clampi(v, 0, 179);
        if (get_key(line, "max", &v) && row_idle(R_SMAX)) s_smax = clampi(v, 1, 180);
        if (get_key(line, "idle", &v)) s_idle_on = (v != 0);
        if (get_key(line, "run", &v)) s_act_running = v;
        if (get_key(line, "act", &v)) s_act_slot = v;
        if (get_key(line, "loop", &v)) s_act_looping = v;
        s_got_status = true;
    } else if (!strncmp(line, "CAL:", 4)) {
        int o[4] = { 0, 0, 0, 0 };
        int n = sscanf(line + 4, "%d,%d,%d,%d", &o[0], &o[1], &o[2], &o[3]);
        for (int j = 0; j < n && j < 4; j++) if (row_idle(R_O1 + j)) s_off[j] = clampi(o[j], -45, 45);
    } else if (!strncmp(line, "AUTO_IDLE:", 10)) {
        s_idle_on = atoi(line + 10) != 0;
    } else if (!strncmp(line, "ACT_STATE:", 10)) {
        if (get_key(line, "running", &v)) s_act_running = v;
        if (get_key(line, "slot", &v)) s_act_slot = v;
        if (get_key(line, "loop", &v)) s_act_looping = v;
    } else if (!strncmp(line, "ACT:", 4)) {
        int slot = atoi(line + 4);
        const char *eq = strchr(line, '=');
        const char *bar = eq ? strchr(eq, '|') : NULL;
        if (slot >= 1 && slot <= 8 && eq && bar && bar > eq + 1) {
            size_t n = (size_t)(bar - eq - 1);
            if (n > sizeof(s_act_name[0]) - 1) n = sizeof(s_act_name[0]) - 1;
            memcpy(s_act_name[slot - 1], eq + 1, n);
            s_act_name[slot - 1][n] = 0;
            s_act_names_dirty = true;
        }
    }
}

static void parse_reply(char *text) {
    char *save = text;
    for (char *p = text; ; p++) {
        if (*p == '\n' || *p == 0) {
            bool end = (*p == 0);
            *p = 0;
            if (*save) parse_line(save);
            if (end) break;
            save = p + 1;
        }
    }
}

// ---------------------------------------------------------------- gyro helpers
static float wrap180(float d) {
    while (d > 180.f) d -= 360.f;
    while (d < -180.f) d += 360.f;
    return d;
}

static int joint_clamp(int j, int v) {
    if (j == 0) return clampi(v, s_cmin, s_cmax);
    return clampi(v, 0, 180);
}

static void joint_set(int j, int v, bool user) {
    v = joint_clamp(j, v);
    s_ang[j] = v;
    s_ang_ms[j] = now_ms();
    (void)user;
    cmd_slot(SL_S1 + j, "s%d %d", j + 1, v);
}

// ---------------------------------------------------------------- presets (motion sequences)
// A preset is a list of steps. A step moves up to two joints along a linear ramp (each track may start after a delay,
// so "at 50 % of the swing" is just delay = ramp / 2) and then holds for hold_ms before the next step starts.
// The tx task plays it by sending ordinary s1 / s2 / s3 commands every loop (about 25 per second per joint), so it needs
// nothing from the receiver and one lost radio frame is repaired by the next one.
// Targets are symbolic so the DOWN / OPEN direction can be flipped on the PRESET page without touching the sequences.
enum { T_SH_DOWN = 0, T_SH_BACK, T_WRIST_MID, T_CLAW_OPEN, T_CLAW_CLOSED };

typedef struct { uint8_t joint, target; uint16_t delay_ms, ramp_ms; } ptrack_t;
typedef struct { uint8_t n; ptrack_t tr[2]; uint16_t hold_ms; } pstep_t;
typedef struct { const char *label; const pstep_t *steps; int n; } preset_t;

// ---- tuning for P&T (Pick & Throw), milliseconds ----
#define PT_SHOULDER_MS   900      // shoulder down / back: slow and gentle
#define PT_WRIST_MS      400
#define PT_CLAW_MS       400
#define PT_CLAW_HOLD_MS  1000     // claw stays open this long before it closes on the object
#define PT_BACK_HOLD_MS  1000     // pause at the back end before the throw
#define PT_THROW_MS      450      // the throw: shoulder sweeps from BACK to DOWN as fast as the ramp allows
#define PT_RELEASE_MS    120      // claw opens completely in this time, starting halfway through the throw

static const pstep_t PT_STEPS[] = {
    { 1, { { J_SHOULDER, T_SH_DOWN,     0,                  PT_SHOULDER_MS } }, 150 },              // 1 shoulder all the way down
    { 1, { { J_WRIST,    T_WRIST_MID,   0,                  PT_WRIST_MS    } }, 100 },              // 2 wrist 50 %
    { 1, { { J_CLAW,     T_CLAW_OPEN,   0,                  PT_CLAW_MS     } }, PT_CLAW_HOLD_MS },  // 3 claw opens, 1 s later ...
    { 1, { { J_CLAW,     T_CLAW_CLOSED, 0,                  PT_CLAW_MS     } }, 150 },              // 4 ... it closes
    { 1, { { J_SHOULDER, T_SH_BACK,     0,                  PT_SHOULDER_MS } }, PT_BACK_HOLD_MS },  // 5 shoulder all the way back, 1 s later ...
    { 2, { { J_SHOULDER, T_SH_DOWN,     0,                  PT_THROW_MS    },                       // 6 ... all the way the other way,
           { J_CLAW,     T_CLAW_OPEN,   PT_THROW_MS / 2,    PT_RELEASE_MS  } }, 0 },                //   claw fully open at 50 % of the swing
};

static const preset_t PRESETS[] = {
    { "P&T  Pick & Throw", PT_STEPS, (int)(sizeof(PT_STEPS) / sizeof(PT_STEPS[0])) },
};
#define PRESET_N ((int)(sizeof(PRESETS) / sizeof(PRESETS[0])))

static int pre_target(int t) {
    switch (t) {
        case T_SH_DOWN:     return s_sh_down180 ? 180 : 0;
        case T_SH_BACK:     return s_sh_down180 ? 0 : 180;
        case T_WRIST_MID:   return 90;
        case T_CLAW_OPEN:   return s_cl_open180 ? 180 : 0;
        case T_CLAW_CLOSED: return s_cl_open180 ? 0 : 180;
    }
    return 90;
}

typedef struct { int preset, step, phase, from[2]; int64_t t0_us; } pre_ctx_t;   // preset 0 = nothing running

static int pre_step_ms(const pstep_t *st) {            // length of the motion part of a step
    int d = 0;
    for (int k = 0; k < st->n; k++) { int e = st->tr[k].delay_ms + st->tr[k].ramp_ms; if (e > d) d = e; }
    return d;
}

static void pre_begin_step(pre_ctx_t *c, int64_t now) {
    const pstep_t *st = &PRESETS[c->preset - 1].steps[c->step];
    for (int k = 0; k < st->n; k++) c->from[k] = s_ang[st->tr[k].joint];     // start from where the arm is: no jump
    c->t0_us = now;
    c->phase = 0;
    s_pre_step = c->step + 1;
}

static void pre_end(pre_ctx_t *c) { c->preset = 0; s_pre_run = 0; s_pre_step = 0; }

static void pre_tick(pre_ctx_t *c, int64_t now) {
    const preset_t *p = &PRESETS[c->preset - 1];
    const pstep_t *st = &p->steps[c->step];
    int dur = pre_step_ms(st);
    int t = (int)((now - c->t0_us) / 1000);
    if (c->phase == 0) {                               // ramps
        for (int k = 0; k < st->n; k++) {
            const ptrack_t *tr = &st->tr[k];
            if (t < tr->delay_ms) continue;
            int tgt = pre_target(tr->target), v;
            if (t >= tr->delay_ms + tr->ramp_ms || tr->ramp_ms == 0) v = tgt;
            else v = c->from[k] + (int)lrintf((float)(tgt - c->from[k]) * (float)(t - tr->delay_ms) / (float)tr->ramp_ms);
            if (v != s_ang[tr->joint]) joint_set(tr->joint, v, false);
        }
        if (t >= dur) c->phase = 1;
    } else if (c->phase == 1) {                        // the radio is lossy: send every final value once more
        for (int k = 0; k < st->n; k++) slot_resend(SL_S1 + st->tr[k].joint);
        c->phase = 2;
    } else if (t >= dur + st->hold_ms) {               // hold finished: next step
        if (++c->step >= p->n) pre_end(c);
        else pre_begin_step(c, now);
    }
}

// ---------------------------------------------------------------- tx task
static void arm_task(void *arg) {
    (void)arg;
    uint8_t seq = 0;
    bool imu_ready = false, first = true;
    int calib_left = 0, fails = 0;
    float gbias[3] = { 0, 0, 0 }, att[3] = { 0, 0, 0 };
    float base[4] = { 90, 90, 90, 90 };
    int last_ver = s_anchor_ver;
    float prev[3] = { 0, 0, 0 }, rel[3] = { 0, 0, 0 };     // rel = continuous rotation since the anchor (no +-180 flip)
    bool roll_hold = false;
    int64_t last_us = esp_timer_get_time();
    const robot_cfg_t *cfg = robot_cfg();
    int64_t last_rx = 0, last_disc = 0, last_hop = esp_timer_get_time(), last_poll = 0, last_probe = 0;
    bool linked = false;
    int hop_i = 0, rr = 0;
    pre_ctx_t pre = { 0 };
    rx_item_t it;
    char cmd[56];

    hop_build(cfg->channel);
    s_chan = robot_link_channel();
    while (s_run) {
        int64_t now = esp_timer_get_time();

        // 1) frames from the arm
        while (rx_pop(&it)) {
            if (!linked) {
                if (!mac_wanted(it.mac)) continue;
                if (robot_link_set_peer(it.mac) != ESP_OK) continue;
                memcpy(s_arm_mac, it.mac, 6);
                linked = true;
                s_bcast = false;
                s_got_status = false;
                last_rx = now;
                queue_clear();
                cmd_once("status");                      // pull everything the web app pulls when it connects
                cmd_once("cal_get");
                cmd_once("action_get");
                ESP_LOGI(TAG, "linked to %02x:%02x:%02x:%02x:%02x:%02x on channel %d", it.mac[0], it.mac[1], it.mac[2],
                         it.mac[3], it.mac[4], it.mac[5], robot_link_channel());
            }
            if (linked && memcmp(it.mac, s_arm_mac, 6) == 0) {
                last_rx = now;
                if (it.chan >= 1 && it.chan <= 13 && it.chan != robot_link_channel()) robot_link_set_channel(it.chan);
                parse_reply(it.data);
            }
        }

        // 2) link lost -> search again
        if (linked && now - last_rx > LINK_TIMEOUT_US) {
            ESP_LOGW(TAG, "link lost, searching again");
            linked = false;
            s_gyro_on = false;
            pre_end(&pre);                               // a preset never keeps running without a link
            s_bcast = false;
            robot_link_set_peer(NULL);
            hop_i = 0;
            robot_link_set_channel(s_hop[0]);
            last_hop = now;
            last_disc = 0;
        }
        s_state = linked ? 1 : 0;

        // 3) gyro: the watch IMU moves the joints
        {
            int64_t t = esp_timer_get_time();
            float dt = (float)(t - last_us) / 1e6f;
            last_us = t;
            if (dt <= 0.f || dt > 0.2f) dt = 0.02f;
            bool want = s_gyro_on && linked;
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
                s_gyro_state = G_OFF;
            }
            if (imu_ready) {
                float a[3], g[3];
                if (qmi8658_read(a, g)) {
                    fails = 0;
                    if (calib_left > 0) {
                        for (int i = 0; i < 3; i++) gbias[i] += g[i] / (float)GYRO_CALIB_SAMPLES;
                        if (--calib_left == 0) {
                            for (int j = 0; j < 4; j++) base[j] = (float)s_ang[j];   // start from the pose the arm has: no jump
                            last_ver = s_anchor_ver;
                            s_gyro_zero_req = false;
                            s_gyro_state = G_RUN;
                        }
                    } else {
                        for (int i = 0; i < 3; i++) g[i] -= gbias[i];
                        float roll_acc  = atan2f(a[1], a[2]) * RAD2DEG;
                        float pitch_acc = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD2DEG;
                        bool reanchor_roll = false;
                        if (first) {
                            att[0] = roll_acc; att[1] = pitch_acc; att[2] = 0; first = false; roll_hold = false;
                            for (int i = 0; i < 3; i++) { prev[i] = att[i]; rel[i] = 0; }
                        } else {
                            // trust the accelerometer only while it reads about 1 g (not while the arm is being jerked)
                            float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
                            float k = (mag > 0.8f && mag < 1.2f) ? 0.03f : 0.0f;
                            float yz = sqrtf(a[1] * a[1] + a[2] * a[2]);
                            if (!roll_hold && yz < ROLL_HOLD_BELOW_G) roll_hold = true;
                            else if (roll_hold && yz > ROLL_RESUME_ABOVE_G) {
                                roll_hold = false;
                                att[0] = roll_acc;
                                reanchor_roll = true;               // carry on from where the shoulder is now
                            }
                            // blend along the SHORT way round: +179 and -179 are 2 deg apart, not 358
                            if (!roll_hold) {
                                float r = att[0] + g[0] * dt;
                                att[0] = wrap180(r + k * wrap180(roll_acc - r));
                            }
                            float pt = att[1] + g[1] * dt;
                            att[1] = pt + k * (pitch_acc - pt);
                            if (fabsf(g[2]) > 0.6f) att[2] += g[2] * dt;
                        }
                        if (reanchor_roll) {
                            prev[0] = att[0]; rel[0] = 0;
                            base[AX_JOINT[0]] = (float)s_ang[AX_JOINT[0]];
                        }
                        if (s_gyro_zero_req) {                       // ZERO: this pose = joints centred at 90
                            for (int i = 0; i < 3; i++) { prev[i] = att[i]; rel[i] = 0; base[AX_JOINT[i]] = 90.f; }
                            s_gyro_zero_req = false;
                            last_ver = s_anchor_ver;
                        }
                        if (last_ver != s_anchor_ver) {              // INVERT / axis changed: keep the joints where they are
                            for (int j = 0; j < 4; j++) base[j] = (float)s_ang[j];
                            for (int i = 0; i < 3; i++) { prev[i] = att[i]; rel[i] = 0; }
                            last_ver = s_anchor_ver;
                        }
                        for (int i = 0; i < 3; i++) { rel[i] += wrap180(att[i] - prev[i]); prev[i] = att[i]; }
                        float gain = (float)s_gain20 * 0.05f;
                        for (int i = 0; i < 3; i++) {
                            if (!(s_ax_en & (1 << i))) { s_gyro_delta[i] = 0; continue; }
                            float sign = i == 0 ? (float)cfg->roll_sign : (i == 1 ? (float)cfg->pitch_sign : (float)cfg->yaw_sign);
                            if (s_invert) sign = -sign;
                            if (s_ax_inv & (1 << i)) sign = -sign;
                            float d = rel[i] * sign * gain;
                            int j = AX_JOINT[i];
                            int v = joint_clamp(j, (int)lrintf(base[j] + d));
                            v = clampi(v, s_ang[j] - GYRO_MAX_STEP_DEG, s_ang[j] + GYRO_MAX_STEP_DEG);
                            s_gyro_delta[i] = (int)lrintf(d);
                            if (v != s_ang[j]) joint_set(j, v, false);
                        }
                    }
                } else if (++fails >= GYRO_MAX_READ_FAILS) {
                    ESP_LOGE(TAG, "IMU read failed %d times: gyro control off", fails);
                    s_gyro_on = false;
                    s_gyro_state = G_MISSING;
                }
            }
        }

        // 3b) presets: start / cancel / play
        if (s_pre_cancel) { s_pre_cancel = false; s_pre_req = 0; pre_end(&pre); }
        if (linked && pre.preset == 0 && s_pre_req >= 1 && s_pre_req <= PRESET_N) {
            pre.preset = s_pre_req;
            pre.step = 0;
            s_pre_req = 0;
            s_gyro_on = false;                           // the preset owns the joints
            s_pre_run = pre.preset;
            pre_begin_step(&pre, now);
            ESP_LOGI(TAG, "preset %d started", pre.preset);
        } else if (!linked) {
            s_pre_req = 0;
        }
        if (linked && pre.preset) pre_tick(&pre, esp_timer_get_time());

        // 4) searching: DISCOVER + channel hopping / linked: commands
        if (!linked) {
            if (now - last_disc >= DISCOVER_EVERY_US) { send_text(ARM_PKT_DISCOVER, seq++, "hello", true); last_disc = now; }
            int64_t dwell = hop_i < s_hop_fast ? DWELL_FAST_US : DWELL_SLOW_US;
            if (now - last_hop >= dwell) {
                hop_i = (hop_i + 1) % s_hop_n;
                robot_link_set_channel(s_hop[hop_i]);
                last_hop = now;
                last_disc = 0;
            }
        } else {
            if (!s_bcast && robot_link_tx_fail_streak() >= BCAST_AFTER_FAILS) {
                s_bcast = true;
                last_probe = now;
                ESP_LOGW(TAG, "arm does not ACK unicast frames: sending commands as broadcast");
            } else if (s_bcast) {
                if (robot_link_tx_fail_streak() == 0) s_bcast = false;
                else if (now - last_probe >= BCAST_PROBE_US) { last_probe = now; send_text(ARM_PKT_CMD, seq++, "status", false); }
            }
            if (pop_once(cmd)) send_text(ARM_PKT_CMD, seq++, cmd, s_bcast);
            if (pop_slot(cmd, &rr)) send_text(ARM_PKT_CMD, seq++, cmd, s_bcast);
            if (now - last_poll >= POLL_EVERY_US) { send_text(ARM_PKT_CMD, seq++, "status", s_bcast); last_poll = now; }
        }
        s_chan = robot_link_channel();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (imu_ready) qmi8658_deinit();
    s_gyro_state = G_OFF;
    s_task = NULL;
    // No vTaskDelete: this runs on a permanent PSRAM-stack worker (media_task_run) and simply returns.
}

// ---------------------------------------------------------------- rows (label + [-] slider [+])
// The scissor lift is wired the other way round: its saved MAX angle is the LOWEST position and the saved MIN angle the
// HIGHEST. The watch therefore shows height, 0 % (MIN) = lowest = angle s_smax, 100 % (MAX) = highest = angle s_smin.
static int lift_pct(void) {
    int span = s_smax - s_smin;
    if (span < 1) span = 1;
    return clampi((s_smax - (int)s_ang[3]) * 100 / span, 0, 100);
}

static int row_get(int r) {
    switch (r) {
        case R_S1: case R_S2: case R_S3: return s_ang[r - R_S1];
        case R_LIFT: return lift_pct();
        case R_O1: case R_O2: case R_O3: case R_O4: return s_off[r - R_O1];
        case R_CMIN: return s_cmin;
        case R_CMAX: return s_cmax;
        case R_SMIN: return s_smin;
        case R_SMAX: return s_smax;
        case R_GAIN: return s_gain20;
    }
    return 0;
}

static void row_text(int r, int v, char *out, size_t n) {
    switch (r) {
        case R_LIFT: snprintf(out, n, "%d %%", v); break;
        case R_O1: case R_O2: case R_O3: case R_O4: snprintf(out, n, "%+d", v); break;
        case R_GAIN: snprintf(out, n, "%d.%02dx", (v * 5) / 100, (v * 5) % 100); break;
        default: snprintf(out, n, "%d", v); break;
    }
}

static void row_apply(int r, int v) {                      // user changed row r to v (clamped by the caller)
    s_edit_ms[r] = now_ms();
    switch (r) {
        case R_S1: case R_S2: case R_S3: joint_set(r - R_S1, v, true); break;
        case R_LIFT: {
            int span = s_smax - s_smin;
            joint_set(3, s_smax - (v * span + 50) / 100, true);
            break;
        }
        case R_O1: case R_O2: case R_O3: case R_O4:
            s_off[r - R_O1] = v;
            cmd_slot(SL_O1 + (r - R_O1), "offset s%d %d", r - R_O1 + 1, v);
            break;
        case R_CMIN: s_cmin = v; if (s_cmax <= v) s_cmax = v + 1; cmd_slot(SL_TEST, "claw_test %d", v); break;
        case R_CMAX: s_cmax = v; if (s_cmin >= v) s_cmin = v - 1; cmd_slot(SL_TEST, "claw_test %d", v); break;
        case R_SMIN: s_smin = v; if (s_smax <= v) s_smax = v + 1; cmd_slot(SL_TEST, "scissor_test %d", v); break;
        case R_SMAX: s_smax = v; if (s_smin >= v) s_smin = v - 1; cmd_slot(SL_TEST, "scissor_test %d", v); break;
        case R_GAIN: s_gain20 = v; s_anchor_ver++; prefs_save(); break;
    }
}

static const int ROW_LO[R_N] = { 0, 0, 0, 0, -45, -45, -45, -45, 0, 1, 0, 1, 10 };
static const int ROW_HI[R_N] = { 180, 180, 180, 100, 45, 45, 45, 45, 179, 180, 179, 180, 80 };

static void row_refresh(int r) {
    row_ui_t *ro = &s_row[r];
    if (!ro->sl) return;
    int v = row_get(r);
    char t[16];
    row_text(r, v, t, sizeof(t));
    lv_label_set_text(ro->val, t);
    if (!lv_obj_has_state(ro->sl, LV_STATE_PRESSED) && row_idle(r)) lv_slider_set_value(ro->sl, v, LV_ANIM_OFF);
}

// gyro or a running preset own the joints: touch edits of them are ignored (the lift S4 is only owned by the gyro)
static bool joints_locked(int r) { return (s_gyro_on && r <= R_LIFT) || (s_pre_run && r <= R_S3); }

static void row_slider_cb(lv_event_t *e) {
    int r = (int)(intptr_t)lv_event_get_user_data(e);
    lv_event_code_t c = lv_event_get_code(e);
    if (c == LV_EVENT_RELEASED) {                          // final value of a drag goes out twice
        if (r <= R_S3) slot_resend(SL_S1 + r);
        else if (r == R_LIFT) slot_resend(SL_S4);
        else if (r >= R_O1 && r <= R_O4) slot_resend(SL_O1 + (r - R_O1));
        else if (r >= R_CMIN && r <= R_SMAX) slot_resend(SL_TEST);
        return;
    }
    if (joints_locked(r)) return;                          // gyro / preset own the joints
    int v = clampi(lv_slider_get_value(lv_event_get_target(e)), ROW_LO[r], ROW_HI[r]);
    if (r == R_S1) v = clampi(v, s_cmin, s_cmax);
    row_apply(r, v);
    row_refresh(r);
}

static void row_step_cb(lv_event_t *e) {
    int ud = (int)(intptr_t)lv_event_get_user_data(e);     // rid * 2 + (plus ? 1 : 0)
    int r = ud / 2, dir = (ud & 1) ? 1 : -1;
    int step = (lv_event_get_code(e) == LV_EVENT_LONG_PRESSED_REPEAT) ? 5 : 1;
    if (joints_locked(r)) return;
    int v = clampi(row_get(r) + dir * step, ROW_LO[r], ROW_HI[r]);
    if (r == R_S1) v = clampi(v, s_cmin, s_cmax);
    row_apply(r, v);
    s_edit_ms[r] = 0;                                      // let the slider follow at once
    row_refresh(r);
    s_edit_ms[r] = now_ms();
    if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
        if (r <= R_S3) slot_resend(SL_S1 + r);
        else if (r == R_LIFT) slot_resend(SL_S4);
    }
}

static lv_obj_t *mk_label(lv_obj_t *parent, const char *text, const lv_font_t *font, lv_color_t col, int x, int y, int w, lv_text_align_t al) {
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, col, 0);
    lv_obj_set_style_text_align(l, al, 0);
    lv_obj_set_width(l, w);
    lv_obj_set_pos(l, x, y);
    return l;
}

static void make_row(lv_obj_t *page, int r, int y, const char *name, uint32_t col) {
    row_ui_t *ro = &s_row[r];
    ro->name = mk_label(page, name, &lv_font_montserrat_14, lv_color_hex(0x9AA5B8), 15, y, 230, LV_TEXT_ALIGN_LEFT);
    ro->val = mk_label(page, "0", &lv_font_montserrat_20, lv_color_white(), 245, y - 3, 150, LV_TEXT_ALIGN_RIGHT);
    lv_obj_t *b = apps_button(page, 15, y + 20, 52, 38, lv_color_hex(0x2A3342), "-", &lv_font_montserrat_20);
    lv_obj_add_event_cb(b, row_step_cb, LV_EVENT_CLICKED, (void *)(intptr_t)(r * 2));
    lv_obj_add_event_cb(b, row_step_cb, LV_EVENT_LONG_PRESSED_REPEAT, (void *)(intptr_t)(r * 2));
    b = apps_button(page, 343, y + 20, 52, 38, lv_color_hex(0x2A3342), "+", &lv_font_montserrat_20);
    lv_obj_add_event_cb(b, row_step_cb, LV_EVENT_CLICKED, (void *)(intptr_t)(r * 2 + 1));
    lv_obj_add_event_cb(b, row_step_cb, LV_EVENT_LONG_PRESSED_REPEAT, (void *)(intptr_t)(r * 2 + 1));
    lv_obj_t *sl = lv_slider_create(page);
    ro->sl = sl;
    lv_obj_set_pos(sl, 86, y + 31);
    lv_obj_set_size(sl, 240, 16);
    lv_slider_set_range(sl, ROW_LO[r], ROW_HI[r]);
    lv_slider_set_value(sl, row_get(r), LV_ANIM_OFF);
    lv_obj_set_style_bg_color(sl, lv_color_hex(0x2A3342), LV_PART_MAIN);
    lv_obj_set_style_bg_color(sl, lv_color_hex(col), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(sl, lv_color_white(), LV_PART_KNOB);
    lv_obj_set_style_pad_all(sl, 8, LV_PART_KNOB);
    lv_obj_set_ext_click_area(sl, 14);
    lv_obj_add_event_cb(sl, row_slider_cb, LV_EVENT_VALUE_CHANGED, (void *)(intptr_t)r);
    lv_obj_add_event_cb(sl, row_slider_cb, LV_EVENT_RELEASED, (void *)(intptr_t)r);
}

// ---------------------------------------------------------------- buttons
static lv_obj_t *new_page(lv_obj_t *root, int y, int h) {
    lv_obj_t *p = lv_obj_create(root);
    lv_obj_remove_style_all(p);
    lv_obj_set_pos(p, 0, y);
    lv_obj_set_size(p, 410, h);
    lv_obj_remove_flag(p, LV_OBJ_FLAG_SCROLLABLE);
    return p;
}

static void build_page(int pg);

// Frees the widgets of a page (the empty container stays) and forgets every pointer into them.
static void page_destroy(int pg) {
    if (!s_built[pg]) return;
    lv_obj_clean(s_page[pg]);
    s_built[pg] = false;
    switch (pg) {
        case PG_ARM:  for (int r = R_S1; r <= R_S3; r++) memset(&s_row[r], 0, sizeof(s_row[r])); break;
        case PG_LIFT: memset(&s_row[R_LIFT], 0, sizeof(s_row[R_LIFT])); s_lift_info = NULL; break;
        case PG_GYRO:
            memset(&s_row[R_GAIN], 0, sizeof(s_row[R_GAIN]));
            s_gyro_btn = s_gyro_lbl = s_inv_btn = s_inv_lbl = s_gyro_info = s_axis_lbl = NULL;
            for (int i = 0; i < 3; i++) s_ax_lbl[i] = s_ax_en_btn[i] = s_ax_en_lbl[i] = s_ax_inv_btn[i] = s_ax_inv_lbl[i] = NULL;
            break;
        case PG_ACT:
            for (int i = 0; i < 8; i++) s_act_btn[i] = s_act_btn_lbl[i] = NULL;
            s_mode_btn = s_mode_lbl = s_idle_btn = s_idle_lbl = NULL;
            break;
        case PG_PRE:
            for (int i = 0; i < 4; i++) s_pre_btn[i] = NULL;
            s_pre_info = s_sh_btn = s_sh_lbl = s_cl_btn = s_cl_lbl = NULL;
            break;
    }
}

static void show_page(int pg) {
    if (!s_built[pg]) {
        // The internal RAM only has room for ONE page next to the radio, SD card and Bluetooth, so the page we leave is
        // freed before the next one is built. (Before, pages piled up: after ARM + LIFT the guard below refused GYRO,
        // ACT and every later page, and the tab did nothing.)
        bool freed_other = false;
        for (int i = 0; i < PG_N; i++) if (i != pg && s_built[i]) { page_destroy(i); freed_other = true; }
        // Building a page costs a few KB of internal RAM. Do not go below a safe reserve (the SD card needs DMA memory).
        if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) < 11000 ||
            heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA) < 5000) {
            ESP_LOGW(TAG, "page %d not built: low internal RAM", pg);
            if (freed_other) build_page(s_cur_page);        // put the page we were on back (its memory was just released)
            return;
        }
        build_page(pg);
    }
    s_cur_page = pg;
    for (int i = 0; i < PG_N; i++) {
        if (i == pg) lv_obj_remove_flag(s_page[i], LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_page[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_bg_color(s_tab[i], i == pg ? lv_color_hex(0x00897B) : lv_color_hex(0x2A3342), 0);
    }
}

static void tab_cb(lv_event_t *e) { show_page((int)(intptr_t)lv_event_get_user_data(e)); }

static void home_cb(lv_event_t *e) {
    (void)e;
    for (int j = 0; j < 4; j++) { s_ang[j] = joint_clamp(j, 90); s_ang_ms[j] = now_ms(); }
    s_gyro_zero_req = false;
    s_anchor_ver++;
    s_pre_cancel = true;
    cmd_once("home");
}

static void idle_cb(lv_event_t *e) {
    (void)e;
    s_gyro_on = false;
    s_pre_cancel = true;
    cmd_once("detach");
}

static void stop_cb(lv_event_t *e) {
    (void)e;
    s_gyro_on = false;                                     // STOP always ends gyro control and any preset too
    s_pre_cancel = true;
    cmd_once("stop");
}

static void claw_preset_cb(lv_event_t *e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);      // 0 close, 1 mid, 2 open: the claw is S3
    if (s_gyro_on || s_pre_run) return;
    int v = i == 0 ? 0 : (i == 1 ? 90 : 180);
    joint_set(J_CLAW, v, true);
    slot_resend(SL_S3);
}

static void lift_preset_cb(lv_event_t *e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);      // 0 min, 1 mid, 2 max
    if (s_gyro_on) return;
    int v = i == 0 ? s_smax : (i == 1 ? (s_smin + s_smax) / 2 : s_smin);     // MIN = lowest (angle s_smax), MAX = highest (angle s_smin)
    joint_set(3, v, true);
    slot_resend(SL_S4);
}

static void lift_nudge_cb(lv_event_t *e) {
    int d = (int)(intptr_t)lv_event_get_user_data(e);      // percent
    if (s_gyro_on) return;
    int v = clampi(lift_pct() + d, 0, 100);
    row_apply(R_LIFT, v);
    s_edit_ms[R_LIFT] = 0;
    row_refresh(R_LIFT);
    s_edit_ms[R_LIFT] = now_ms();
    slot_resend(SL_S4);
}

static void gyro_cb(lv_event_t *e) {
    (void)e;
    if (!s_link_ok || s_state != 1 || s_pre_run) return;
    bool on = !s_gyro_on;
    if (on) s_gyro_state = G_CALIB;
    s_gyro_on = on;
}

static void zero_cb(lv_event_t *e) { (void)e; if (s_gyro_on) s_gyro_zero_req = true; }

static void invert_cb(lv_event_t *e) {
    (void)e;
    s_invert = !s_invert;
    s_anchor_ver++;
    prefs_save();
}

// AXIS button, as in the Servo app: one axis at a time, plus ALL
static void axis_cb(lv_event_t *e) {
    (void)e;
    s_ax_en = (s_ax_en == 1) ? 2 : (s_ax_en == 2) ? 4 : (s_ax_en == 4) ? 7 : 1;
    s_anchor_ver++;                                        // keep the joints where they are
    prefs_save();
}

static void ax_en_cb(lv_event_t *e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    s_ax_en ^= (uint8_t)(1 << i);
    s_anchor_ver++;
    prefs_save();
}

static void ax_inv_cb(lv_event_t *e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    s_ax_inv ^= (uint8_t)(1 << i);
    s_anchor_ver++;
    prefs_save();
}

static void act_cb(lv_event_t *e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    s_gyro_on = false;
    s_pre_cancel = true;                                   // the arm's own action takes over
    cmd_once(s_act_loop_mode ? "action_loop %d" : "action_run %d", i + 1);
}

static void preset_cb(lv_event_t *e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    if (!s_link_ok || s_state != 1) return;
    if (s_pre_run) { s_pre_cancel = true; return; }        // tap again while it runs = stop where it is
    s_gyro_on = false;
    s_pre_req = i + 1;
}

static void sh_dir_cb(lv_event_t *e) { (void)e; if (s_pre_run) return; s_sh_down180 = !s_sh_down180; prefs_save(); }
static void cl_dir_cb(lv_event_t *e) { (void)e; if (s_pre_run) return; s_cl_open180 = !s_cl_open180; prefs_save(); }

static void act_mode_cb(lv_event_t *e) { (void)e; s_act_loop_mode = !s_act_loop_mode; }
static void act_sync_cb(lv_event_t *e) { (void)e; cmd_once("action_get"); cmd_once("status"); cmd_once("cal_get"); }

static void idle_toggle_cb(lv_event_t *e) {
    (void)e;
    s_idle_on = !s_idle_on;
    cmd_once("autoidle %s", s_idle_on ? "on" : "off");
}

// ---------------------------------------------------------------- UI refresh
static void set_btn(lv_obj_t *btn, lv_obj_t *lbl, bool on, uint32_t on_col, const char *on_t, const char *off_t) {
    lv_label_set_text(lbl, on ? on_t : off_t);
    lv_obj_set_style_bg_color(btn, on ? lv_color_hex(on_col) : lv_color_hex(0x2A3342), 0);
}

static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    lv_obj_t *st = apps_status_label();
    if (!st) return;
    bool linked = (s_state == 1);

    if (!s_link_ok) lv_label_set_text(st, "RADIO ERROR");
    else if (linked) lv_label_set_text_fmt(st, "LINKED  CH %d", s_chan);
    else lv_label_set_text_fmt(st, "SEARCH  CH %d", s_chan);

    if (!linked || !s_link_ok) {
        lv_obj_remove_flag(s_search_panel, LV_OBJ_FLAG_HIDDEN);
        if (!s_link_ok) {
            lv_label_set_text(s_search_lbl, s_fail_msg);
        } else {
            uint32_t sent = 0, failed = 0;
            robot_link_tx_stats(&sent, &failed);
            lv_label_set_text_fmt(s_search_lbl, "Searching for the arm...\nCH %d   sent %u   heard %u\n\nPower the arm receiver on.\nIt connects by itself.",
                                  s_chan, (unsigned)sent, (unsigned)s_rx_total);
        }
        return;
    }
    lv_obj_add_flag(s_search_panel, LV_OBJ_FLAG_HIDDEN);

    for (int r = 0; r < R_N; r++) row_refresh(r);
    if (s_built[PG_LIFT]) lv_label_set_text_fmt(s_lift_info, "S4 angle %d deg   range %d - %d", s_ang[3], s_smin, s_smax);

    // gyro page
    if (s_built[PG_GYRO]) {
    bool gon = s_gyro_on;
    set_btn(s_gyro_btn, s_gyro_lbl, gon, 0x2E7D32, "GYRO: ON", "GYRO: OFF");
    set_btn(s_inv_btn, s_inv_lbl, s_invert, 0xEF6C00, "INVERT: ON", "INVERT: OFF");
    lv_label_set_text(s_axis_lbl, s_ax_en == 1 ? "AXIS: ROLL" : s_ax_en == 2 ? "AXIS: PITCH" :
                                  s_ax_en == 4 ? "AXIS: YAW" : s_ax_en == 7 ? "AXIS: ALL" : "AXIS: MIX");
    static const char *AXN[3] = { "ROLL -> S2 ARM", "PITCH -> S3 CLAW", "YAW -> S1 WRIST" };
    for (int i = 0; i < 3; i++) {
        set_btn(s_ax_en_btn[i], s_ax_en_lbl[i], s_ax_en & (1 << i), 0x2E7D32, "ON", "OFF");
        set_btn(s_ax_inv_btn[i], s_ax_inv_lbl[i], s_ax_inv & (1 << i), 0xEF6C00, "INV", "inv");
        if (s_gyro_state == G_RUN && (s_ax_en & (1 << i))) lv_label_set_text_fmt(s_ax_lbl[i], "%s  %+d", AXN[i], s_gyro_delta[i]);
        else lv_label_set_text(s_ax_lbl[i], AXN[i]);
    }
    switch (s_gyro_state) {
        case G_CALIB:   lv_label_set_text(s_gyro_info, "Hold still... calibrating"); break;
        case G_RUN:     lv_label_set_text(s_gyro_info, "Gyro drives the arm. ZERO = centre (90)"); break;
        case G_MISSING: lv_label_set_text(s_gyro_info, "IMU (QMI8658) not found"); break;
        default:        lv_label_set_text(s_gyro_info, "Gyro off"); break;
    }
    }

    // action page
    if (s_built[PG_ACT]) {
    if (s_act_names_dirty) {
        s_act_names_dirty = false;
        for (int i = 0; i < 8; i++) lv_label_set_text(s_act_btn_lbl[i], s_act_name[i]);
    }
    for (int i = 0; i < 8; i++) {
        bool on = s_act_running && s_act_slot == i + 1;
        lv_obj_set_style_bg_color(s_act_btn[i], on ? (s_act_looping ? lv_color_hex(0x00897B) : lv_color_hex(0x2E7D32)) : lv_color_hex(0x2A3342), 0);
    }
    set_btn(s_mode_btn, s_mode_lbl, s_act_loop_mode, 0x6A1B9A, "LOOP", "RUN");
    set_btn(s_idle_btn, s_idle_lbl, s_idle_on, 0x2E7D32, "AUTO-IDLE ON", "AUTO-IDLE OFF");
    }

    // preset page
    if (s_built[PG_PRE]) {
        int run = s_pre_run;
        for (int i = 0; i < PRESET_N; i++)
            lv_obj_set_style_bg_color(s_pre_btn[i], run == i + 1 ? lv_color_hex(0x2E7D32) : lv_color_hex(0x6A1B9A), 0);
        if (run) lv_label_set_text_fmt(s_pre_info, "Running: step %d / %d   (tap again = stop)", s_pre_step, PRESETS[run - 1].n);
        else lv_label_set_text(s_pre_info, "Ready. Tap a preset to run it.");
        lv_label_set_text_fmt(s_sh_lbl, "SHOULDER DOWN = %d", s_sh_down180 ? 180 : 0);
        lv_label_set_text_fmt(s_cl_lbl, "CLAW OPEN = %d", s_cl_open180 ? 180 : 0);
    }
}

// Stops the tx task and closes the radio (used on a failed start and when the app is closed).
static void link_stop(void) {
    s_gyro_on = false;
    s_pre_cancel = true;
    s_run = false;
    for (int i = 0; i < 100 && s_task != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));
    robot_link_set_rx_cb(NULL);
    robot_link_close();
}

static void on_close(void) {
    s_gyro_on = false;
    s_pre_cancel = true;
    s_run = false;
    for (int i = 0; i < 100 && s_task != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));
    robot_link_set_rx_cb(NULL);
    robot_link_close();
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    s_gyro_state = G_OFF;
}

static void build_page(int which) {
    if (which < 0 || which >= PG_N || s_built[which]) return;
    s_built[which] = true;
    lv_obj_t *pg = s_page[which];
    switch (which) {
    case PG_ARM: {
    // ---- ARM page ----
    make_row(pg, R_S1, 0, "S1 WRIST  (deg)", 0x38BDF8);
    make_row(pg, R_S2, 64, "S2 ARM  (deg)", 0x38BDF8);
    make_row(pg, R_S3, 128, "S3 CLAW  (deg)", 0x38BDF8);
    static const char *CP[3] = { "CLOSE", "MID", "OPEN" };
    for (int i = 0; i < 3; i++) {
        lv_obj_t *b = apps_button(pg, 15 + i * 130, 202, 120, 52, i == 1 ? lv_color_hex(0x0284C7) : lv_color_hex(0x0369A1), CP[i], &lv_font_montserrat_20);
        lv_obj_add_event_cb(b, claw_preset_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }
    mk_label(pg, "CLOSE / MID / OPEN move the claw (S3): 0 / 90 / 180.\n+ / - : tap = 1 deg, hold = 5 deg", &lv_font_montserrat_14,
             lv_color_hex(0x6B7688), 15, 262, 380, LV_TEXT_ALIGN_CENTER);

        break;
    }
    case PG_LIFT: {
    // ---- LIFT page ----
    make_row(pg, R_LIFT, 0, "SCISSOR LIFT HEIGHT  (S4)", 0xFBBF24);
    s_lift_info = mk_label(pg, "", &lv_font_montserrat_14, lv_color_hex(0xFBBF24), 15, 66, 380, LV_TEXT_ALIGN_CENTER);
    static const char *LN[4] = { "-10%", "-1%", "+1%", "+10%" };
    static const int LD[4] = { -10, -1, 1, 10 };
    for (int i = 0; i < 4; i++) {
        lv_obj_t *b = apps_button(pg, 15 + i * 96, 94, 88, 52, lv_color_hex(0x2A3342), LN[i], &lv_font_montserrat_20);
        lv_obj_add_event_cb(b, lift_nudge_cb, LV_EVENT_CLICKED, (void *)(intptr_t)LD[i]);
    }
    static const char *MN[3] = { "MIN", "MID", "MAX" };
    for (int i = 0; i < 3; i++) {
        lv_obj_t *b = apps_button(pg, 15 + i * 130, 160, 120, 64, i == 1 ? lv_color_hex(0x0284C7) : lv_color_hex(0x0369A1), MN[i], &lv_font_montserrat_20);
        lv_obj_add_event_cb(b, lift_preset_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }
    mk_label(pg, "Height 0 % = MIN = lowest,\n100 % = MAX = highest.", &lv_font_montserrat_14,
             lv_color_hex(0x6B7688), 15, 240, 380, LV_TEXT_ALIGN_CENTER);

        break;
    }
    case PG_GYRO: {
    // ---- GYRO page ----
    s_gyro_btn = apps_button(pg, 15, 0, 185, 50, lv_color_hex(0x2A3342), "GYRO: OFF", &lv_font_montserrat_20);
    s_gyro_lbl = lv_obj_get_child(s_gyro_btn, 0);
    lv_obj_add_event_cb(s_gyro_btn, gyro_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *zb = apps_button(pg, 210, 0, 185, 50, lv_color_hex(0x2A3342), "ZERO", &lv_font_montserrat_20);
    lv_obj_add_event_cb(zb, zero_cb, LV_EVENT_CLICKED, NULL);
    s_inv_btn = apps_button(pg, 15, 58, 185, 46, lv_color_hex(0x2A3342), "INVERT: OFF", &lv_font_montserrat_20);
    s_inv_lbl = lv_obj_get_child(s_inv_btn, 0);
    lv_obj_add_event_cb(s_inv_btn, invert_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *ab = apps_button(pg, 210, 58, 185, 46, lv_color_hex(0x2A3342), "AXIS: MIX", &lv_font_montserrat_20);
    s_axis_lbl = lv_obj_get_child(ab, 0);
    lv_obj_add_event_cb(ab, axis_cb, LV_EVENT_CLICKED, NULL);
    make_row(pg, R_GAIN, 108, "SENSITIVITY", 0xA855F7);
    for (int i = 0; i < 3; i++) {
        int y = 180 + i * 44;
        s_ax_lbl[i] = mk_label(pg, "", &lv_font_montserrat_14, lv_color_white(), 15, y + 12, 230, LV_TEXT_ALIGN_LEFT);
        s_ax_en_btn[i] = apps_button(pg, 250, y, 70, 38, lv_color_hex(0x2A3342), "OFF", &lv_font_montserrat_14);
        s_ax_en_lbl[i] = lv_obj_get_child(s_ax_en_btn[i], 0);
        lv_obj_add_event_cb(s_ax_en_btn[i], ax_en_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        s_ax_inv_btn[i] = apps_button(pg, 325, y, 70, 38, lv_color_hex(0x2A3342), "inv", &lv_font_montserrat_14);
        s_ax_inv_lbl[i] = lv_obj_get_child(s_ax_inv_btn[i], 0);
        lv_obj_add_event_cb(s_ax_inv_btn[i], ax_inv_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }
    s_gyro_info = mk_label(pg, "", &lv_font_montserrat_14, lv_color_hex(0x7DD3FC), 15, 296, 380, LV_TEXT_ALIGN_CENTER);

        break;
    }
    case PG_ACT: {
    // ---- ACT page ----
    s_act_names_dirty = true;
    for (int i = 0; i < 8; i++) {
        s_act_btn[i] = apps_button(pg, 15 + (i % 2) * 193, (i / 2) * 58, 187, 52, lv_color_hex(0x2A3342), "", &lv_font_montserrat_14);
        s_act_btn_lbl[i] = lv_obj_get_child(s_act_btn[i], 0);
        lv_obj_add_event_cb(s_act_btn[i], act_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }
    s_mode_btn = apps_button(pg, 15, 238, 80, 44, lv_color_hex(0x2A3342), "RUN", &lv_font_montserrat_14);
    s_mode_lbl = lv_obj_get_child(s_mode_btn, 0);
    lv_obj_add_event_cb(s_mode_btn, act_mode_cb, LV_EVENT_CLICKED, NULL);
    s_idle_btn = apps_button(pg, 101, 238, 214, 44, lv_color_hex(0x2A3342), "AUTO-IDLE OFF", &lv_font_montserrat_14);
    s_idle_lbl = lv_obj_get_child(s_idle_btn, 0);
    lv_obj_add_event_cb(s_idle_btn, idle_toggle_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *sb = apps_button(pg, 321, 238, 74, 44, lv_color_hex(0x00838F), "SYNC", &lv_font_montserrat_14);
    lv_obj_add_event_cb(sb, act_sync_cb, LV_EVENT_CLICKED, NULL);
    mk_label(pg, "Tap an action to run it (RUN) or repeat it (LOOP).\nPrograms are edited in the web control centre.", &lv_font_montserrat_14,
             lv_color_hex(0x6B7688), 15, 288, 380, LV_TEXT_ALIGN_CENTER);

        break;
    }
    case PG_PRE: {
    // ---- PRESET page ----
    for (int i = 0; i < PRESET_N && i < 4; i++) {
        s_pre_btn[i] = apps_button(pg, 15, i * 70, 380, 62, lv_color_hex(0x6A1B9A), PRESETS[i].label, &lv_font_montserrat_20);
        lv_obj_add_event_cb(s_pre_btn[i], preset_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }
    int y = (PRESET_N < 4 ? PRESET_N : 4) * 70;
    s_pre_info = mk_label(pg, "", &lv_font_montserrat_14, lv_color_hex(0x7DD3FC), 15, y + 2, 380, LV_TEXT_ALIGN_CENTER);
    lv_label_set_long_mode(s_pre_info, LV_LABEL_LONG_WRAP);
    s_sh_btn = apps_button(pg, 15, y + 44, 187, 44, lv_color_hex(0x2A3342), "", &lv_font_montserrat_14);
    s_sh_lbl = lv_obj_get_child(s_sh_btn, 0);
    lv_obj_add_event_cb(s_sh_btn, sh_dir_cb, LV_EVENT_CLICKED, NULL);
    s_cl_btn = apps_button(pg, 208, y + 44, 187, 44, lv_color_hex(0x2A3342), "", &lv_font_montserrat_14);
    s_cl_lbl = lv_obj_get_child(s_cl_btn, 0);
    lv_obj_add_event_cb(s_cl_btn, cl_dir_cb, LV_EVENT_CLICKED, NULL);
    mk_label(pg, "Shoulder = S2 ARM.  If a preset moves the wrong\nway, tap SHOULDER / CLAW to flip it (saved).\nSTOP cancels a running preset.", &lv_font_montserrat_14,
             lv_color_hex(0x6B7688), 15, y + 96, 380, LV_TEXT_ALIGN_CENTER);

        break;
    }
    }
}

// ---------------------------------------------------------------- build
void apps_open_hand(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("Arm", lv_color_hex(0xFFB74D), on_close, true);
    if (!root) return;

    static const char *DEF_NAMES[8] = { "Home", "Open & Lift", "Grab & Lower", "Pick & Place", "Wave", "Sweep", "Rest", "Nod" };
    for (int i = 0; i < 8; i++) strcpy(s_act_name[i], DEF_NAMES[i]);
    s_act_names_dirty = true;
    for (int j = 0; j < 4; j++) { s_ang[j] = 90; s_off[j] = 0; s_ang_ms[j] = 0; }
    for (int r = 0; r < R_N; r++) s_edit_ms[r] = 0;
    s_cmin = 0; s_cmax = 180; s_smin = 0; s_smax = 180;
    s_idle_on = false; s_act_running = s_act_slot = s_act_looping = 0; s_act_loop_mode = false; s_got_status = false;
    s_gyro_on = false; s_gyro_zero_req = false; s_gyro_state = G_OFF; s_anchor_ver = 0;
    s_pre_req = 0; s_pre_cancel = false; s_pre_run = 0; s_pre_step = 0;
    s_cur_page = PG_ARM;
    for (int i = 0; i < 3; i++) s_gyro_delta[i] = 0;
    s_state = 0; s_rx_total = 0; s_bcast = false; s_rx_r = s_rx_w = 0;
    memset(s_row, 0, sizeof(s_row));
    memset(s_built, 0, sizeof(s_built));
    s_fail_msg = "";
    s_link_ok = false;
    queue_clear();
    prefs_load();
    heap_log("open");

    // ---- tab row ----
    static const char *TN[PG_N] = { "ARM", "LIFT", "GYRO", "ACT", "PRESET" };
    for (int i = 0; i < PG_N; i++) {
        s_tab[i] = apps_button(root, 15 + i * 76, 78, 70, 40, lv_color_hex(0x2A3342), TN[i], &lv_font_montserrat_14);
        lv_obj_add_event_cb(s_tab[i], tab_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        s_page[i] = new_page(root, 124, 314);
    }

    show_page(PG_ARM);

    // ---- always visible: HOME / IDLE / STOP ----
    lv_obj_t *b = apps_button(root, 15, 446, 118, 48, lv_color_hex(0x0284C7), "HOME", &lv_font_montserrat_20);
    lv_obj_add_event_cb(b, home_cb, LV_EVENT_CLICKED, NULL);
    b = apps_button(root, 143, 446, 124, 48, lv_color_hex(0xF59E0B), "IDLE", &lv_font_montserrat_20);
    lv_obj_set_style_text_color(lv_obj_get_child(b, 0), lv_color_black(), 0);
    lv_obj_add_event_cb(b, idle_cb, LV_EVENT_CLICKED, NULL);
    b = apps_button(root, 277, 446, 118, 48, lv_color_hex(0xEF4444), "STOP", &lv_font_montserrat_20);
    lv_obj_add_event_cb(b, stop_cb, LV_EVENT_CLICKED, NULL);

    // ---- search overlay (covers the pages until the arm answers) ----
    s_search_panel = lv_obj_create(root);
    lv_obj_remove_style_all(s_search_panel);
    lv_obj_set_pos(s_search_panel, 0, 122);
    lv_obj_set_size(s_search_panel, 410, 318);
    lv_obj_set_style_bg_color(s_search_panel, lv_color_hex(0x0B0F19), 0);
    lv_obj_set_style_bg_opa(s_search_panel, LV_OPA_90, 0);
    lv_obj_add_flag(s_search_panel, LV_OBJ_FLAG_CLICKABLE);          // swallow touches until linked
    lv_obj_remove_flag(s_search_panel, LV_OBJ_FLAG_SCROLLABLE);
    s_search_lbl = mk_label(s_search_panel, "", &lv_font_montserrat_20, lv_color_white(), 15, 80, 380, LV_TEXT_ALIGN_CENTER);
    lv_label_set_long_mode(s_search_lbl, LV_LABEL_LONG_WRAP);

    // ---- radio + tx task (started LAST, after the screen is built, so a low-memory start can be backed out cleanly) ----
    heap_log("ui built");
    robot_link_set_rx_cb(on_rx);
    s_link_ok = (robot_link_open(ROBOT_HAND) == ESP_OK);
    if (!s_link_ok) {
        robot_link_set_rx_cb(NULL);
        s_fail_msg = "ESP-NOW could not start.\nTurn the hotspot off and try again.";
        ESP_LOGE(TAG, "ESP-NOW could not start");
    }
    heap_log("radio open");
    s_run = s_link_ok;
    // The tx task runs on a PSRAM-stack worker: the internal RAM is too full for a 5 KB stack (a free 9 KB block is the
    // largest piece left, and the SD card / Wi-Fi need the remainder as DMA memory). Falls back to a normal task.
    if (s_link_ok && media_task_run(arm_task, NULL, 5, &s_task) != pdPASS &&
        task_create_retry(arm_task, "arm_tx", ARM_TASK_STACK, NULL, 5, &s_task, 4) != pdPASS) {
        s_task = NULL;
        link_stop();
        s_link_ok = false;
        s_fail_msg = "Not enough memory for the arm link.\nGo back and try again.";
        ESP_LOGE(TAG, "arm_tx task could not start (no internal RAM)");
    }
    if (s_link_ok) {
        size_t dma = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (dma < LOW_DMA_BYTES) {          // the SD card / Wi-Fi need a little DMA RAM: running out of it aborts the watch
            ESP_LOGE(TAG, "low memory after start (DMA largest %u B): shutting the link down", (unsigned)dma);
            link_stop();
            s_link_ok = false;
            s_fail_msg = "Not enough memory for the arm link.\nGo back and try again.";
        }
    }
    heap_log("started");
    s_timer = lv_timer_create(ui_timer_cb, 100, NULL);
    for (int r = 0; r < R_N; r++) row_refresh(r);
    ui_timer_cb(NULL);
}
