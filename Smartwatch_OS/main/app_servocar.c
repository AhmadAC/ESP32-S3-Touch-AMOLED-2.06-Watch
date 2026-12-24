// File: Smartwatch_OS/main/app_servocar.c
//
// ServoCar: drives 4 x 360 degree servos on the ESP32_Zero_ServoDC board over ESP-NOW.
// The watch sends the state of all four wheels every 100 ms; the board staggers the servos and stops them
// if the watch goes quiet. Wheels are identified by the GPIO their servo is on (SETUP screen).
//
// SD card: a setup backup shared from the web app (.json or .txt in the card's top folder) is loaded when the app
// opens, if it changed since the last load. SETUP > LOAD SD loads it again. The newest matching file wins.
#include "apps_hub.h"
#include "robot_link.h"
#include "sd_card.h"
#include "cJSON.h"
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <strings.h>
#include <stdio.h>
#include <stdlib.h>
#include <dirent.h>
#include <sys/stat.h>

#define NVS_NS            "smartwatch"
#define NVS_KEY           "servocar2"      // new key: replaces the settings saved with the old default wiring
#define NVS_HASH_KEY      "car_sdhash"     // fingerprint of the SD file already loaded
#define SD_FILE_MAX       65536
#define LINK_TIMEOUT_US   2500000
#define SEND_EVERY_US     100000
#define TEST_US           700000

enum { M_STOP, M_FWD, M_REV, M_TURN_L, M_TURN_R, M_SPIN_L, M_SPIN_R, M_BACK_L, M_BACK_R };
// left / right direction for each move
static const int8_t DIRS[9][2] = { {0,0}, {1,1}, {-1,-1}, {0,1}, {1,0}, {-1,1}, {1,-1}, {0,-1}, {-1,0} };
static const char *WHEEL[4] = { "Front L", "Front R", "Back L", "Back R" };
static const char *SCOPE[3] = { "ALL", "FRONT", "BACK" };

typedef struct {
    uint8_t gpio[4];       // 0 = none
    uint8_t inv[4];
    uint8_t speed, gap, hold, scope;
} car_cfg_t;

static car_cfg_t s_cfg;
static const char *s_note = "";
static int64_t s_note_until = 0;
static volatile int s_move = M_STOP;
static volatile int s_test_wheel = -1;
static volatile int64_t s_test_until = 0;
static volatile bool s_run = false, s_linked = false;
static volatile bool s_status_new = false;
static volatile uint8_t s_flags = 0, s_rep_chan = 0;
static uint8_t s_rx_mac[6];
static bool s_link_ok = false;
static TaskHandle_t s_task = NULL;
static lv_timer_t *s_timer = NULL;

static lv_obj_t *s_pad[9], *s_scope_btn[3], *s_speed_lbl, *s_hold_btn, *s_info;
static lv_obj_t *s_setup = NULL, *s_pin_lbl[4], *s_inv_btn[4], *s_gap_lbl;

// ---------------------------------------------------------------- settings
static void cfg_load(void) {
    // Defaults from the "Car" setup: Fl = GPIO 4, Fr = 6, Bl = 9, Br = 10. Right side wheels are inverted.
    car_cfg_t def = { .gpio = { 4, 6, 9, 10 }, .inv = { 0, 1, 0, 1 }, .speed = 40, .gap = 40, .hold = 0, .scope = 0 };
    s_cfg = def;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        car_cfg_t c;
        size_t n = sizeof(c);
        if (nvs_get_blob(h, NVS_KEY, &c, &n) == ESP_OK && n == sizeof(c) && c.scope < 3) s_cfg = c;
        nvs_close(h);
    }
}

static void cfg_save(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, NVS_KEY, &s_cfg, sizeof(s_cfg));
        nvs_commit(h);
        nvs_close(h);
    }
}

// ---------------------------------------------------------------- SD card backup
static int json_int(const cJSON *o, const char *key, int fallback, int lo, int hi) {
    const cJSON *v = cJSON_GetObjectItem(o, key);
    if (!cJSON_IsNumber(v)) return fallback;
    return v->valueint < lo ? lo : (v->valueint > hi ? hi : v->valueint);
}

static bool name_ends_with(const char *name, const char *end) {
    size_t n = strlen(name), e = strlen(end);
    return n >= e && strcasecmp(name + n - e, end) == 0;
}

// Fills `out` from one saved setup. Wheels follow the web app's rule: the chosen servo id, else the servo whose
// name ends in fl / fr / bl / br. Returns false if it has no usable 360 wheel.
static bool apply_profile(const cJSON *profile, car_cfg_t *out) {
    static const char *KEY[4] = { "FL", "FR", "BL", "BR" };
    const cJSON *servos = cJSON_GetObjectItem(profile, "servos");
    const cJSON *linked = cJSON_GetObjectItem(profile, "linked");
    const cJSON *wheels = cJSON_GetObjectItem(linked, "wheels");
    if (!cJSON_IsArray(servos) || !cJSON_IsObject(wheels)) return false;

    int found = 0;
    for (int i = 0; i < 4; i++) {
        const cJSON *w = cJSON_GetObjectItem(wheels, KEY[i]);
        const cJSON *id = cJSON_GetObjectItem(w, "id");
        out->gpio[i] = 0;
        out->inv[i] = cJSON_IsTrue(cJSON_GetObjectItem(w, "inv"));
        const cJSON *s;
        cJSON_ArrayForEach(s, servos) {
            const char *type = cJSON_GetStringValue(cJSON_GetObjectItem(s, "type"));
            const char *name = cJSON_GetStringValue(cJSON_GetObjectItem(s, "name"));
            if (!type || strcmp(type, "cont") != 0) continue;
            bool match = cJSON_IsNumber(id) ? json_int(s, "id", -2, 0, 255) == id->valueint
                                            : (name && name_ends_with(name, KEY[i]));
            if (match) {
                out->gpio[i] = (uint8_t)json_int(s, "gpio", 0, 0, 48);
                if (out->gpio[i]) found++;
                break;
            }
        }
    }
    if (!found) return false;

    out->speed = (uint8_t)json_int(linked, "speed", out->speed, 10, 100);
    out->gap = (uint8_t)json_int(linked, "gap", out->gap, 20, 200);
    const cJSON *hold = cJSON_GetObjectItem(linked, "hold");
    if (cJSON_IsBool(hold)) out->hold = cJSON_IsTrue(hold);
    const char *scope = cJSON_GetStringValue(cJSON_GetObjectItem(linked, "scope"));
    if (scope) out->scope = strcmp(scope, "front") == 0 ? 1 : (strcmp(scope, "back") == 0 ? 2 : 0);
    return true;
}

// The file holds a list of setups; the last usable one is taken.
static bool parse_backup(const char *text, car_cfg_t *out) {
    cJSON *root = cJSON_Parse(text);
    if (!root) return false;
    bool ok = false;
    if (cJSON_IsArray(root)) {
        for (int i = cJSON_GetArraySize(root) - 1; i >= 0 && !ok; i--) {
            car_cfg_t c = s_cfg;
            ok = apply_profile(cJSON_GetArrayItem(root, i), &c);
            if (ok) *out = c;
        }
    } else {
        car_cfg_t c = s_cfg;
        ok = apply_profile(root, &c);
        if (ok) *out = c;
    }
    cJSON_Delete(root);
    return ok;
}

// Returns a message for the screen, or NULL when there is nothing new to report.
static const char *sd_load(bool force) {
    if (!sd_card_mount()) return force ? "No SD card" : NULL;
    DIR *dir = opendir(SD_MOUNT_POINT);
    if (!dir) return force ? "Could not read the SD card" : NULL;

    car_cfg_t best = s_cfg;
    time_t best_time = 0;
    uint32_t best_hash = 0;
    bool have = false;
    static char path[300];
    struct dirent *d;
    while ((d = readdir(dir)) != NULL) {
        if (d->d_name[0] == '.' || !(name_ends_with(d->d_name, ".json") || name_ends_with(d->d_name, ".txt"))) continue;
        snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, d->d_name);
        struct stat st;
        if (stat(path, &st) != 0 || st.st_size <= 0 || st.st_size > SD_FILE_MAX) continue;
        if (have && st.st_mtime < best_time) continue;
        char *text = malloc(st.st_size + 1);
        if (!text) continue;
        FILE *f = fopen(path, "rb");
        size_t n = f ? fread(text, 1, st.st_size, f) : 0;
        if (f) fclose(f);
        text[n] = 0;
        car_cfg_t c;
        if (parse_backup(text, &c)) {
            uint32_t h = 2166136261u;                     // FNV-1a
            for (size_t i = 0; i < n; i++) h = (h ^ (uint8_t)text[i]) * 16777619u;
            best = c;
            best_time = st.st_mtime;
            best_hash = h;
            have = true;
        }
        free(text);
    }
    closedir(dir);
    if (!have) return force ? "No setup file on the SD card" : NULL;

    nvs_handle_t h;
    uint32_t old = 0;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return "Could not save settings";
    nvs_get_u32(h, NVS_HASH_KEY, &old);
    if (!force && old == best_hash) { nvs_close(h); return NULL; }   // keep changes made on the watch
    nvs_set_u32(h, NVS_HASH_KEY, best_hash);
    nvs_commit(h);
    nvs_close(h);
    s_cfg = best;
    cfg_save();
    return "Settings loaded from SD";
}

// ---------------------------------------------------------------- radio
static void on_rx(const uint8_t *mac, const uint8_t *data, int len) {
    if (len != (int)sizeof(servo_packet_t) || data[0] != 'W' || data[1] != 'S' || data[2] != SERVO_PKT_STATUS) return;
    if (s_status_new) return;                        // the task has not read the last one yet
    servo_packet_t p;
    memcpy(&p, data, sizeof(p));
    memcpy(s_rx_mac, mac, 6);
    s_flags = p.flags;
    s_rep_chan = p.channel;
    s_status_new = true;
}

// Same matching as the Servo app: servo_mac= may be the base MAC or the SoftAP MAC.
static bool mac_wanted(const uint8_t *mac) {
    static const uint8_t any[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    const uint8_t *want = robot_cfg()->servo_mac;
    if (memcmp(want, any, 6) == 0) return true;
    int d = (int)mac[5] - (int)want[5];
    return memcmp(want, mac, 5) == 0 && d >= -3 && d <= 3;
}

static uint8_t wheel_angle(int i, int dir) {
    if (s_cfg.inv[i]) dir = -dir;
    return (uint8_t)((900 + dir * s_cfg.speed * 9 + 5) / 10);
}

static void send_drive(uint8_t seq) {
    drive_packet_t p = { .magic = { 'W', 'S' }, .type = SERVO_PKT_DRIVE, .seq = seq, .gap_ms = s_cfg.gap };
    int move = s_move, test = s_test_wheel;
    if (test >= 0 && esp_timer_get_time() >= s_test_until) { s_test_wheel = test = -1; }
    for (int i = 0; i < 4; i++) {
        bool front = i < 2;
        bool used = s_cfg.scope == 0 || (s_cfg.scope == 1) == front;
        int dir = used ? DIRS[move][i & 1] : 0;
        if (test >= 0) dir = (i == test) ? 1 : 0;
        p.wheel[i].gpio = s_cfg.gpio[i];
        p.wheel[i].angle = wheel_angle(i, dir);
    }
    robot_link_send(&p, sizeof(p));
}

static void car_task(void *arg) {
    (void)arg;
    const uint8_t first = robot_cfg()->channel;
    const uint8_t hops[4] = { first, 1, 6, 11 };
    uint8_t seq = 0;
    int hop = 0;
    int64_t last_rx = 0, last_tx = 0, last_hop = esp_timer_get_time();
    int last_move = M_STOP, last_test = -1;

    while (s_run) {
        int64_t now = esp_timer_get_time();
        if (s_status_new) {
            if (mac_wanted(s_rx_mac) && (s_linked || robot_link_set_peer(s_rx_mac) == ESP_OK)) {
                s_linked = true;
                last_rx = now;
                if (s_rep_chan >= 1 && s_rep_chan <= 13 && s_rep_chan != robot_link_channel())
                    robot_link_set_channel(s_rep_chan);
            }
            s_status_new = false;
        }
        if (s_linked && now - last_rx > LINK_TIMEOUT_US) {
            s_linked = false;
            s_move = M_STOP;                         // never resume driving after a lost link
            robot_link_set_peer(NULL);
        }
        if (s_linked) {
            if (s_move != last_move || s_test_wheel != last_test || now - last_tx >= SEND_EVERY_US) {
                last_move = s_move;
                last_test = s_test_wheel;
                send_drive(seq++);
                last_tx = now;
            }
        } else {
            if (now - last_hop >= 700000) {
                hop = (hop + 1) % 4;
                if (hops[hop] >= 1 && hops[hop] <= 13) robot_link_set_channel(hops[hop]);
                last_hop = now;
            }
            if (now - last_tx >= SEND_EVERY_US) {
                servo_packet_t d = { .magic = { 'W', 'S' }, .type = SERVO_PKT_DISCOVER, .seq = seq++ };
                robot_link_send_broadcast(&d, sizeof(d));
                last_tx = now;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (s_linked) {                                  // closing: stop the wheels
        s_move = M_STOP;
        s_test_wheel = -1;
        for (int i = 0; i < 4; i++) { send_drive(seq++); vTaskDelay(pdMS_TO_TICKS(20)); }
    }
    s_task = NULL;
    vTaskDelete(NULL);
}

// ---------------------------------------------------------------- UI
static void paint(lv_obj_t *b, bool on, uint32_t off_col) {
    lv_obj_set_style_bg_color(b, lv_color_hex(on ? 0x6D28D9 : off_col), 0);
}

static void refresh(void) {
    for (int i = 0; i < 9; i++) paint(s_pad[i], i != M_STOP && i == s_move, i == M_STOP ? 0xC62828 : 0x2A3342);
    for (int i = 0; i < 3; i++) paint(s_scope_btn[i], i == s_cfg.scope, 0x2A3342);
    lv_label_set_text_fmt(s_speed_lbl, "Speed %d%%", s_cfg.speed);
    lv_label_set_text(lv_obj_get_child(s_hold_btn, 0), s_cfg.hold ? "HOLD" : "LATCH");
    if (!s_setup) return;
    for (int i = 0; i < 4; i++) {
        if (s_cfg.gpio[i]) lv_label_set_text_fmt(s_pin_lbl[i], "GPIO %d", s_cfg.gpio[i]);
        else lv_label_set_text(s_pin_lbl[i], "NONE");
        paint(s_inv_btn[i], s_cfg.inv[i], 0x2A3342);
    }
    lv_label_set_text_fmt(s_gap_lbl, "Delay %d ms", s_cfg.gap);
}

static void drive(int move) {
    s_test_wheel = -1;
    s_move = s_linked ? move : M_STOP;
    refresh();
}

static void pad_cb(lv_event_t *e) {
    int move = (int)(intptr_t)lv_event_get_user_data(e);
    lv_event_code_t c = lv_event_get_code(e);
    if (move == M_STOP) {
        if (c == LV_EVENT_PRESSED) drive(M_STOP);
    } else if (s_cfg.hold) {
        if (c == LV_EVENT_PRESSED) drive(move);
        else if ((c == LV_EVENT_RELEASED || c == LV_EVENT_PRESS_LOST) && s_move == move) drive(M_STOP);
    } else if (c == LV_EVENT_CLICKED) {
        drive(move);
    }
}

static void scope_cb(lv_event_t *e) {
    s_cfg.scope = (uint8_t)(intptr_t)lv_event_get_user_data(e);
    cfg_save();
    refresh();
}

static void speed_cb(lv_event_t *e) {
    int v = s_cfg.speed + (int)(intptr_t)lv_event_get_user_data(e);
    s_cfg.speed = (uint8_t)(v < 10 ? 10 : (v > 100 ? 100 : v));
    cfg_save();
    refresh();
}

static void hold_cb(lv_event_t *e) {
    (void)e;
    s_cfg.hold = !s_cfg.hold;
    cfg_save();
    drive(M_STOP);
}

// GPIO choices for a wheel: none, then the pins the ESP32-S3-Zero breaks out for servos.
static void pin_cb(lv_event_t *e) {
    static const uint8_t pins[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13 };
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    int k = 0;
    while (k < (int)sizeof(pins) - 1 && pins[k] != s_cfg.gpio[i]) k++;
    s_cfg.gpio[i] = pins[(k + 1) % sizeof(pins)];
    for (int j = 0; j < 4; j++)                       // one pin can only be one wheel
        if (j != i && s_cfg.gpio[i] && s_cfg.gpio[j] == s_cfg.gpio[i]) s_cfg.gpio[j] = 0;
    cfg_save();
    refresh();
}

static void inv_cb(lv_event_t *e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    s_cfg.inv[i] = !s_cfg.inv[i];
    cfg_save();
    refresh();
}

static void test_cb(lv_event_t *e) {
    if (!s_linked) return;
    s_move = M_STOP;
    s_test_until = esp_timer_get_time() + TEST_US;
    s_test_wheel = (int)(intptr_t)lv_event_get_user_data(e);
}

static void gap_cb(lv_event_t *e) {
    int v = s_cfg.gap + (int)(intptr_t)lv_event_get_user_data(e);
    s_cfg.gap = (uint8_t)(v < 20 ? 20 : (v > 200 ? 200 : v));
    cfg_save();
    refresh();
}

static lv_obj_t *button(lv_obj_t *p, int x, int y, int w, int h, const char *text, lv_event_cb_t cb, int arg) {
    lv_obj_t *b = apps_button(p, x, y, w, h, lv_color_hex(0x2A3342), text, &lv_font_montserrat_20);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, (void *)(intptr_t)arg);
    return b;
}

static lv_obj_t *text(lv_obj_t *p, int x, int y, int w, const lv_font_t *font) {
    lv_obj_t *l = lv_label_create(p);
    lv_obj_set_pos(l, x, y);
    lv_obj_set_width(l, w);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(l, "");
    return l;
}

static void done_cb(lv_event_t *e) {
    (void)e;
    if (s_setup) { lv_obj_delete_async(s_setup); s_setup = NULL; }
}

static void note(const char *msg) {
    if (!msg) return;
    s_note = msg;
    s_note_until = esp_timer_get_time() + 4000000;
}

static void load_cb(lv_event_t *e) {
    (void)e;
    drive(M_STOP);
    note(sd_load(true));
    refresh();
    // The message line is under this panel, so close it to show the result.
    if (s_setup) { lv_obj_delete_async(s_setup); s_setup = NULL; }
}

static void setup_cb(lv_event_t *e) {
    (void)e;
    if (s_setup) return;
    drive(M_STOP);
    s_setup = lv_obj_create(lv_obj_get_parent(s_info));
    lv_obj_remove_style_all(s_setup);
    lv_obj_set_pos(s_setup, 0, 80);
    lv_obj_set_size(s_setup, 410, 422);
    lv_obj_set_style_bg_color(s_setup, lv_color_hex(0x0B0F19), 0);
    lv_obj_set_style_bg_opa(s_setup, LV_OPA_COVER, 0);
    lv_obj_add_flag(s_setup, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_setup, LV_OBJ_FLAG_SCROLLABLE);
    for (int i = 0; i < 4; i++) {
        int y = 8 + i * 66;
        lv_obj_t *n = text(s_setup, 14, y + 18, 90, &lv_font_montserrat_20);
        lv_label_set_text(n, WHEEL[i]);
        lv_obj_t *pb = button(s_setup, 108, y, 110, 58, "", pin_cb, i);
        s_pin_lbl[i] = lv_obj_get_child(pb, 0);
        s_inv_btn[i] = button(s_setup, 224, y, 76, 58, "INV", inv_cb, i);
        button(s_setup, 306, y, 90, 58, "TEST", test_cb, i);
    }
    button(s_setup, 30, 282, 80, 56, "-", gap_cb, -10);
    s_gap_lbl = text(s_setup, 115, 298, 180, &lv_font_montserrat_20);
    button(s_setup, 300, 282, 80, 56, "+", gap_cb, 10);
    button(s_setup, 50, 352, 150, 56, "LOAD SD", load_cb, 0);
    button(s_setup, 210, 352, 150, 56, "DONE", done_cb, 0);
    refresh();
}

static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    lv_obj_t *st = apps_status_label();
    if (!st) return;
    lv_label_set_text(st, !s_link_ok ? "RADIO ERROR" : (s_linked ? "LINKED" : "SEARCHING"));
    const char *msg = esp_timer_get_time() < s_note_until ? s_note : "";
    if (s_linked && !(s_flags & SERVO_STATUS_DRIVE_OK)) msg = "Update the board firmware";
    else if (s_linked && (s_flags & SERVO_STATUS_NO_WHEEL)) msg = "A wheel pin has no 360 servo: see SETUP";
    lv_label_set_text(s_info, msg);
    if (!s_linked) refresh();
}

static void on_close(void) {
    s_move = M_STOP;
    s_run = false;                                    // the task sends the final stop packets
    for (int i = 0; i < 40 && s_task != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));
    robot_link_set_rx_cb(NULL);
    robot_link_close();
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    s_setup = NULL;                                   // deleted together with the app root
}

void apps_open_servocar(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("ServoCar", lv_color_hex(0xA78BFA), on_close, true);
    if (!root) return;

    cfg_load();
    s_note_until = 0;
    note(sd_load(false));
    s_move = M_STOP; s_test_wheel = -1; s_linked = false; s_status_new = false; s_flags = 0; s_setup = NULL;

    for (int i = 0; i < 3; i++) s_scope_btn[i] = button(root, 17 + i * 127, 82, 122, 46, SCOPE[i], scope_cb, i);

    static const uint8_t order[9] = { M_TURN_L, M_FWD, M_TURN_R, M_SPIN_L, M_STOP, M_SPIN_R, M_BACK_L, M_REV, M_BACK_R };
    static const char *name[9] = { "TURN L", "FWD", "TURN R", "SPIN L", "STOP", "SPIN R", "BACK L", "REV", "BACK R" };
    for (int i = 0; i < 9; i++) {
        int m = order[i];
        s_pad[m] = apps_button(root, 17 + (i % 3) * 127, 136 + (i / 3) * 78, 122, 72, lv_color_hex(0x2A3342),
                               name[i], &lv_font_montserrat_20);
        lv_obj_add_event_cb(s_pad[m], pad_cb, LV_EVENT_ALL, (void *)(intptr_t)m);
    }

    button(root, 30, 374, 80, 46, "-", speed_cb, -10);
    s_speed_lbl = text(root, 115, 386, 180, &lv_font_montserrat_20);
    button(root, 300, 374, 80, 46, "+", speed_cb, 10);
    s_hold_btn = button(root, 50, 428, 150, 46, "HOLD", hold_cb, 0);
    button(root, 210, 428, 150, 46, "SETUP", setup_cb, 0);
    s_info = text(root, 40, 480, 330, &lv_font_montserrat_14);

    robot_link_set_rx_cb(on_rx);
    s_link_ok = (robot_link_open(ROBOT_SERVO) == ESP_OK);
    s_run = s_link_ok;
    if (s_link_ok) xTaskCreate(car_task, "servocar", 4096, NULL, 5, &s_task);
    s_timer = lv_timer_create(ui_timer_cb, 150, NULL);
    refresh();
}
