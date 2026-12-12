// File: Smartwatch_OS/main/alarms.c
#include "alarms.h"
#include "file_explorer.h"
#include "mp3_player.h"
#include "beeper.h"
#include "hardware_button.h"
#include "phone_link.h"
#include "ui_app.h"
#include "bsp/esp-bsp.h"
#include "lvgl.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static const char *TAG = "ALARMS";

#define NVS_NS        "smartwatch"
#define NVS_KEY       "alarms"
#define TIME_VALID    1700000000      // anything earlier = clock never set
#define MAX_SLEEP_S   600             // re-check at least every 10 min (the phone may have changed the clock)
#define MISSED_S      120             // an alarm older than this at evaluation time is skipped, not rung

static SemaphoreHandle_t s_mx = NULL;
static alarm_t   s_al[ALARM_MAX];
static int       s_n = 0;
static volatile uint32_t s_ver = 1;
static esp_timer_handle_t s_timer = NULL;
static time_t    s_last_eval = 0;
static time_t    s_snooze_at = 0;
static uint8_t   s_snooze_for = 0;    // alarm id the snooze belongs to

static void lock(void)   { if (s_mx) xSemaphoreTake(s_mx, portMAX_DELAY); }
static void unlock(void) { if (s_mx) xSemaphoreGive(s_mx); }

// ---------------------------------------------------------------- storage
static void save_locked(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    if (s_n > 0) nvs_set_blob(h, NVS_KEY, s_al, sizeof(alarm_t) * (size_t)s_n);
    else         nvs_erase_key(h, NVS_KEY);
    nvs_commit(h);
    nvs_close(h);
}

static void load(void) {
    s_n = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    size_t sz = sizeof(s_al);
    if (nvs_get_blob(h, NVS_KEY, s_al, &sz) == ESP_OK && sz % sizeof(alarm_t) == 0) {
        s_n = (int)(sz / sizeof(alarm_t));
        if (s_n > ALARM_MAX) s_n = ALARM_MAX;
    }
    nvs_close(h);
    for (int i = 0; i < s_n; i++) {
        s_al[i].label[ALARM_LABEL_MAX] = 0;
        if (s_al[i].hour > 23) s_al[i].hour = 0;
        if (s_al[i].min > 59) s_al[i].min = 0;
        s_al[i].days &= 0x7F;
    }
}

// ---------------------------------------------------------------- scheduling
// First time strictly after `from` at which alarm `a` rings (0 = never).
static time_t next_occurrence(const alarm_t *a, time_t from) {
    struct tm base;
    localtime_r(&from, &base);
    for (int d = 0; d < 9; d++) {
        struct tm t = base;
        t.tm_mday += d; t.tm_hour = a->hour; t.tm_min = a->min; t.tm_sec = 0; t.tm_isdst = -1;
        time_t tt = mktime(&t);
        if (tt <= from) continue;
        struct tm chk;
        localtime_r(&tt, &chk);
        if (a->days == 0 || ((a->days >> chk.tm_wday) & 1)) return tt;
    }
    return 0;
}

static void ring_start(const char *label, uint8_t hour, uint8_t min);
static uint8_t s_ring_id;

static void arm(time_t now) {
    time_t next = 0;
    for (int i = 0; i < s_n; i++) {
        if (!s_al[i].enabled) continue;
        time_t t = next_occurrence(&s_al[i], now);
        if (t && (!next || t < next)) next = t;
    }
    if (s_snooze_at && (!next || s_snooze_at < next)) next = s_snooze_at;
    int64_t wait = next ? (int64_t)(next - now) : MAX_SLEEP_S;
    if (wait > MAX_SLEEP_S) wait = MAX_SLEEP_S;
    if (wait < 1) wait = 1;
    esp_timer_stop(s_timer);
    esp_timer_start_once(s_timer, (uint64_t)wait * 1000000ULL);
}

static void evaluate(void) {
    time_t now = time(NULL);
    if (now < TIME_VALID) { esp_timer_stop(s_timer); esp_timer_start_once(s_timer, 30ULL * 1000000ULL); return; }

    char label[ALARM_LABEL_MAX + 1] = ""; uint8_t rh = 0, rm = 0, rid = 0; bool fire = false, dirty = false;
    lock();
    if (s_last_eval == 0 || now < s_last_eval) s_last_eval = now;          // first run / clock set backwards: nothing is "missed"
    for (int i = 0; i < s_n; i++) {
        alarm_t *a = &s_al[i];
        if (!a->enabled) continue;
        time_t t = next_occurrence(a, s_last_eval);
        if (t && t <= now) {
            if (a->days == 0) { a->enabled = false; dirty = true; }        // one-shot: off after it was due
            if (now - t <= MISSED_S && !fire) {
                fire = true; rh = a->hour; rm = a->min; rid = a->id;
                snprintf(label, sizeof(label), "%s", a->label);
            }
        }
    }
    if (s_snooze_at && now >= s_snooze_at) {
        s_snooze_at = 0;
        if (!fire) {
            fire = true; rid = s_snooze_for;
            struct tm tm; localtime_r(&now, &tm); rh = (uint8_t)tm.tm_hour; rm = (uint8_t)tm.tm_min;
            snprintf(label, sizeof(label), "Snooze");
        }
    }
    s_last_eval = now;
    if (dirty) { save_locked(); s_ver++; }
    arm(now);
    unlock();
    if (dirty) phone_link_tk_changed();
    if (fire) { s_ring_id = rid; ring_start(label, rh, rm); }
}

static void timer_cb(void *arg) { (void)arg; evaluate(); }

void alarms_reschedule(void) {
    if (!s_timer) return;
    lock();
    s_last_eval = 0;                      // the clock moved: start the "missed" window again from the new time
    unlock();
    evaluate();
}

// ---------------------------------------------------------------- list operations
void alarms_init(void) {
    if (s_mx) return;
    s_mx = xSemaphoreCreateMutex();
    const esp_timer_create_args_t ta = { .callback = timer_cb, .name = "alarm" };
    esp_timer_create(&ta, &s_timer);
    lock(); load(); unlock();
    ESP_LOGI(TAG, "%d alarm(s) loaded", s_n);
    evaluate();
}

int alarms_count(void) { lock(); int n = s_n; unlock(); return n; }
uint32_t alarms_version(void) { return s_ver; }

bool alarms_get_at(int index, alarm_t *out) {
    bool ok = false;
    lock();
    if (index >= 0 && index < s_n) { *out = s_al[index]; ok = true; }
    unlock();
    return ok;
}

bool alarms_get(uint8_t id, alarm_t *out) {
    bool ok = false;
    lock();
    for (int i = 0; i < s_n; i++) if (s_al[i].id == id) { *out = s_al[i]; ok = true; break; }
    unlock();
    return ok;
}

static void changed(void) { s_ver++; phone_link_tk_changed(); }

static void sanitize(alarm_t *a) {
    if (a->hour > 23) a->hour = 23;
    if (a->min > 59) a->min = 59;
    a->days &= 0x7F;
    a->label[ALARM_LABEL_MAX] = 0;
    for (char *p = a->label; *p; p++) if ((unsigned char)*p < 32 || (unsigned char)*p > 126) *p = '?';   // the watch font is ASCII only
}

int alarms_add(const alarm_t *in) {
    if (!s_mx || !in) return -1;
    int id = -1;
    lock();
    if (s_n < ALARM_MAX) {
        alarm_t a = *in; sanitize(&a);
        for (int cand = 1; cand < 256 && id < 0; cand++) {
            bool used = false;
            for (int i = 0; i < s_n; i++) if (s_al[i].id == cand) { used = true; break; }
            if (!used) id = cand;
        }
        a.id = (uint8_t)id;
        s_al[s_n++] = a;
        save_locked();
        arm(time(NULL));
    }
    unlock();
    if (id > 0) { changed(); evaluate(); }
    return id;
}

bool alarms_update(const alarm_t *in) {
    if (!s_mx || !in) return false;
    bool ok = false;
    lock();
    for (int i = 0; i < s_n; i++) {
        if (s_al[i].id == in->id) { alarm_t a = *in; sanitize(&a); s_al[i] = a; ok = true; break; }
    }
    if (ok) { save_locked(); s_last_eval = time(NULL); arm(s_last_eval); }
    unlock();
    if (ok) changed();
    return ok;
}

bool alarms_remove(uint8_t id) {
    if (!s_mx) return false;
    bool ok = false;
    lock();
    for (int i = 0; i < s_n; i++) {
        if (s_al[i].id == id) {
            for (int k = i; k < s_n - 1; k++) s_al[k] = s_al[k + 1];
            s_n--; ok = true; break;
        }
    }
    if (ok) {
        if (s_snooze_for == id) s_snooze_at = 0;
        save_locked(); arm(time(NULL));
    }
    unlock();
    if (ok) changed();
    return ok;
}

bool alarms_set_enabled(uint8_t id, bool on) {
    alarm_t a;
    if (!alarms_get(id, &a)) return false;
    a.enabled = on;
    return alarms_update(&a);
}

void alarms_describe_days(uint8_t days, char *out, size_t n) {
    static const char *N[7] = { "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat" };
    days &= 0x7F;
    if (days == 0)    { snprintf(out, n, "Once"); return; }
    if (days == 0x7F) { snprintf(out, n, "Every day"); return; }
    if (days == 0x3E) { snprintf(out, n, "Mon - Fri"); return; }
    if (days == 0x41) { snprintf(out, n, "Weekends"); return; }
    out[0] = 0;
    static const int ORDER[7] = { 1, 2, 3, 4, 5, 6, 0 };
    for (int k = 0; k < 7; k++) {
        int d = ORDER[k];
        if (!((days >> d) & 1)) continue;
        size_t l = strlen(out);
        snprintf(out + l, n - l, "%s%s", l ? " " : "", N[d]);
    }
}

// ---------------------------------------------------------------- ringing
#define RATE    16000
#define CHUNK   320                       // 20 ms
#define AMP     26000.0f

static volatile bool s_ring_stop = true;
static volatile bool s_ring_snooze = false;
static TaskHandle_t  s_ring_task = NULL;
static lv_obj_t     *s_overlay = NULL;
static char          s_ring_label[ALARM_LABEL_MAX + 1];
static uint8_t       s_ring_h, s_ring_m;

bool alarm_ringing(void) { return s_ring_task != NULL && !s_ring_stop; }
void alarm_stop(void)    { s_ring_snooze = false; s_ring_stop = true; }
void alarm_snooze(void)  { s_ring_snooze = true;  s_ring_stop = true; }

static void ov_stop_cb(lv_event_t *e)   { (void)e; alarm_stop(); }
static void ov_snooze_cb(lv_event_t *e) { (void)e; alarm_snooze(); }

static lv_obj_t *ov_button(lv_obj_t *p, int x, int w, lv_color_t col, const char *txt, lv_event_cb_t cb) {
    lv_obj_t *b = lv_button_create(p);
    lv_obj_set_pos(b, x, 380);
    lv_obj_set_size(b, w, 76);
    lv_obj_set_style_radius(b, 22, 0);
    lv_obj_set_style_bg_color(b, col, 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_center(l);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    return b;
}

static void overlay_show(void) {
    if (!bsp_display_lock(1000)) return;
    if (!s_overlay) {
        s_overlay = lv_obj_create(lv_layer_top());
        lv_obj_remove_style_all(s_overlay);
        lv_obj_set_size(s_overlay, 410, 502);
        lv_obj_set_pos(s_overlay, 0, 0);
        lv_obj_set_style_bg_color(s_overlay, lv_color_hex(0x0B2A4A), 0);
        lv_obj_set_style_bg_opa(s_overlay, LV_OPA_COVER, 0);
        lv_obj_add_flag(s_overlay, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(s_overlay, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_t *t = lv_label_create(s_overlay);
        lv_label_set_text(t, "ALARM");
        lv_obj_set_style_text_font(t, &lv_font_montserrat_32, 0);
        lv_obj_set_style_text_color(t, lv_color_hex(0xFFB74D), 0);
        lv_obj_align(t, LV_ALIGN_TOP_MID, 0, 70);
        char buf[8]; snprintf(buf, sizeof(buf), "%02d:%02d", s_ring_h, s_ring_m);
        lv_obj_t *c = lv_label_create(s_overlay);
        lv_label_set_text(c, buf);
        lv_obj_set_style_text_font(c, &lv_font_montserrat_48, 0);
        lv_obj_set_style_text_color(c, lv_color_white(), 0);
        lv_obj_align(c, LV_ALIGN_TOP_MID, 0, 150);
        lv_obj_t *l = lv_label_create(s_overlay);
        lv_label_set_text(l, s_ring_label);
        lv_obj_set_width(l, 340);
        lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xB0BEC5), 0);
        lv_obj_align(l, LV_ALIGN_TOP_MID, 0, 250);
        ov_button(s_overlay, 24, 170, lv_color_hex(0x455A64), "Snooze", ov_snooze_cb);
        ov_button(s_overlay, 216, 170, lv_color_hex(0xD32F2F), "Stop", ov_stop_cb);
    }
    bsp_display_unlock();
}

static void overlay_hide(void) {
    if (!bsp_display_lock(1000)) return;
    if (s_overlay) { lv_obj_delete(s_overlay); s_overlay = NULL; }
    lv_obj_invalidate(lv_screen_active());
    bsp_display_unlock();
}

static void ring_task(void *arg) {
    (void)arg;
    if (beeper_active()) { beeper_stop(); vTaskDelay(pdMS_TO_TICKS(150)); }
    mp3_player_stop_audio();
    audio_stop_wav();
    audio_boost(true);                               // full volume even if the watch is muted
    bool audio = false;
    for (int i = 0; i < 10 && !audio; i++) {         // the speaker may still be released by another app
        audio = audio_out_open(RATE, 1, 16);
        if (!audio) vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (!is_screen_on) screen_set_on(true);          // wakes the panel and leaves low-power mode
    overlay_show();
    ESP_LOGI(TAG, "ringing %02d:%02d \"%s\"%s", s_ring_h, s_ring_m, s_ring_label, audio ? "" : " (no audio)");
    phone_link_tk_changed();

    static int16_t buf[CHUNK];
    static const float NOTE[3] = { 988.f, 1319.f, 1760.f };       // B5 E6 A6: rising "wake up" figure, then a pause
    const uint32_t NOTE_LEN = RATE * 11 / 100, NOTE_STEP = RATE * 16 / 100, CYC = RATE * 14 / 10;
    uint32_t n = 0; float phase = 0.f;
    int64_t end_us = esp_timer_get_time() + (int64_t)ALARM_RING_SECONDS * 1000000;
    while (!s_ring_stop && esp_timer_get_time() < end_us) {
        if (!audio) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        for (int i = 0; i < CHUNK; i++, n++) {
            uint32_t c = n % CYC, k = c / NOTE_STEP, p = c - k * NOTE_STEP;
            float v = 0.f;
            if (k < 3 && p < NOTE_LEN) {
                float a = 1.f;
                if (p < 64) a = (float)p / 64; else if (p > NOTE_LEN - 64) a = (float)(NOTE_LEN - p) / 64;
                v = (phase < 0.5f ? AMP : -AMP) * a;
                phase += NOTE[k] / RATE;
                if (phase >= 1.f) phase -= 1.f;
            }
            buf[i] = (int16_t)v;
        }
        if (audio_out_write(buf, sizeof(buf)) < 0) audio = false;
    }
    bool snooze = s_ring_snooze;
    ESP_LOGI(TAG, "ring end (%s)", snooze ? "snooze" : "stop");
    if (audio) audio_out_release();
    audio_boost(false);
    overlay_hide();
    s_ring_stop = true;
    s_ring_task = NULL;
    if (snooze) {
        lock();
        s_snooze_at = time(NULL) + ALARM_SNOOZE_MIN * 60;
        s_snooze_for = s_ring_id;
        arm(time(NULL));
        unlock();
    }
    phone_link_tk_changed();
    ui_user_activity();
    vTaskDelete(NULL);
}

static void ring_start(const char *label, uint8_t hour, uint8_t min) {
    if (s_ring_task) return;                          // already ringing: the second alarm is ignored
    snprintf(s_ring_label, sizeof(s_ring_label), "%s", label ? label : "");
    s_ring_h = hour; s_ring_m = min; s_ring_snooze = false; s_ring_stop = false;
    if (xTaskCreate(ring_task, "alarm_ring", 6144, NULL, 6, &s_ring_task) != pdPASS) { s_ring_stop = true; s_ring_task = NULL; }
}

bool alarm_test(void) {
    if (s_ring_task) return false;
    time_t now = time(NULL); struct tm tm; localtime_r(&now, &tm);
    ring_start("Test", (uint8_t)tm.tm_hour, (uint8_t)tm.tm_min);
    return s_ring_task != NULL;
}

// ================================================================= stopwatch
static portMUX_TYPE s_sw_mux = portMUX_INITIALIZER_UNLOCKED;
static bool     s_sw_run = false;
static int64_t  s_sw_start_us = 0, s_sw_acc_us = 0;
static uint32_t s_sw_laps[SW_LAPS_MAX];
static int      s_sw_nlaps = 0;
static volatile uint32_t s_sw_ver = 1;

static uint32_t sw_elapsed_locked(void) {
    int64_t us = s_sw_acc_us + (s_sw_run ? esp_timer_get_time() - s_sw_start_us : 0);
    return (uint32_t)(us / 1000);
}

void sw_start(void) {
    portENTER_CRITICAL(&s_sw_mux);
    bool did = !s_sw_run;
    if (did) { s_sw_run = true; s_sw_start_us = esp_timer_get_time(); }
    portEXIT_CRITICAL(&s_sw_mux);
    if (did) { s_sw_ver++; phone_link_tk_changed(); }
}

void sw_stop(void) {
    portENTER_CRITICAL(&s_sw_mux);
    bool did = s_sw_run;
    if (did) { s_sw_acc_us += esp_timer_get_time() - s_sw_start_us; s_sw_run = false; }
    portEXIT_CRITICAL(&s_sw_mux);
    if (did) { s_sw_ver++; phone_link_tk_changed(); }
}

void sw_reset(void) {
    portENTER_CRITICAL(&s_sw_mux);
    s_sw_run = false; s_sw_acc_us = 0; s_sw_start_us = 0; s_sw_nlaps = 0;
    portEXIT_CRITICAL(&s_sw_mux);
    s_sw_ver++; phone_link_tk_changed();
}

bool sw_lap(void) {
    portENTER_CRITICAL(&s_sw_mux);
    bool ok = s_sw_run && s_sw_nlaps < SW_LAPS_MAX;
    if (ok) s_sw_laps[s_sw_nlaps++] = sw_elapsed_locked();
    portEXIT_CRITICAL(&s_sw_mux);
    if (ok) { s_sw_ver++; phone_link_tk_changed(); }
    return ok;
}

void sw_laps_clear(void) {
    portENTER_CRITICAL(&s_sw_mux);
    s_sw_nlaps = 0;
    portEXIT_CRITICAL(&s_sw_mux);
    s_sw_ver++; phone_link_tk_changed();
}

bool sw_running(void) { return s_sw_run; }
uint32_t sw_elapsed_ms(void) {
    portENTER_CRITICAL(&s_sw_mux);
    uint32_t v = sw_elapsed_locked();
    portEXIT_CRITICAL(&s_sw_mux);
    return v;
}
int sw_lap_count(void) { return s_sw_nlaps; }
uint32_t sw_lap_total_ms(int i) { return (i >= 0 && i < s_sw_nlaps) ? s_sw_laps[i] : 0; }
uint32_t sw_version(void) { return s_sw_ver; }
