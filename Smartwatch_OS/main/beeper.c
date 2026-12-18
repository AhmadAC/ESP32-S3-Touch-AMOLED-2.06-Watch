// File: Smartwatch_OS/main/beeper.c
#include "beeper.h"
#include "file_explorer.h"
#include "mp3_player.h"
#include "hardware_button.h"
#include "phone_link.h"
#include "task_util.h"
#include "bsp/esp-bsp.h"
#include "lvgl.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BEEPER";

#define RATE        16000
#define CHUNK       320                 // 20 ms: also the reaction time of a stop request
#define CYCLE       (RATE * 12 / 10)    // 1.2 s: three 150 ms beeps (every 250 ms), then a pause
#define BEEP_STEP   (RATE / 4)
#define BEEP_LEN    (RATE * 15 / 100)
#define RAMP        48                  // samples of fade in / out: no clicks
#define TONE_HZ     2400                // small speakers are loudest around 2-3 kHz
#define AMPLITUDE   30000.0f
#define DEFAULT_S   30
#define MAX_S       120

static volatile bool     s_stop = true;
static volatile uint32_t s_deadline_ms;
static TaskHandle_t      s_task = NULL;
static lv_obj_t         *s_overlay = NULL;
static volatile int      s_ovl_en = -1;         // -1 = not read from NVS yet; default off

bool beeper_overlay_enabled(void) {
    if (s_ovl_en < 0) {
        uint8_t v = 0;                              // default: OFF (nothing saved yet)
        nvs_handle_t h;
        if (nvs_open("smartwatch", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "beep_ovl", &v); nvs_close(h); }
        s_ovl_en = v ? 1 : 0;
    }
    return s_ovl_en == 1;
}

void beeper_overlay_set(bool on) {
    s_ovl_en = on ? 1 : 0;
    nvs_handle_t h;
    if (nvs_open("smartwatch", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "beep_ovl", on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Beeping screen %s", on ? "enabled" : "disabled");
}

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void overlay_click_cb(lv_event_t *e) { (void)e; beeper_stop(); }

static void overlay_show(void) {
    if (!bsp_display_lock(1000)) return;
    if (!s_overlay) {
        s_overlay = lv_obj_create(lv_layer_top());
        lv_obj_remove_style_all(s_overlay);
        lv_obj_set_size(s_overlay, 410, 502);
        lv_obj_set_pos(s_overlay, 0, 0);
        lv_obj_set_style_bg_color(s_overlay, lv_color_hex(0x7A0F0F), 0);
        lv_obj_set_style_bg_opa(s_overlay, LV_OPA_COVER, 0);
        lv_obj_add_flag(s_overlay, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(s_overlay, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_event_cb(s_overlay, overlay_click_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *t = lv_label_create(s_overlay);
        lv_label_set_text(t, "Beeping...");
        lv_obj_set_style_text_font(t, &lv_font_montserrat_32, 0);
        lv_obj_set_style_text_color(t, lv_color_white(), 0);
        lv_obj_align(t, LV_ALIGN_CENTER, 0, -30);
        lv_obj_t *s = lv_label_create(s_overlay);
        lv_label_set_text(s, "Tap or press a button to stop");
        lv_obj_set_style_text_font(s, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(s, lv_color_white(), 0);
        lv_obj_align(s, LV_ALIGN_CENTER, 0, 30);
    }
    bsp_display_unlock();
}

static void overlay_hide(void) {
    if (!bsp_display_lock(1000)) return;
    if (s_overlay) { lv_obj_delete(s_overlay); s_overlay = NULL; }
    lv_obj_invalidate(lv_screen_active());
    bsp_display_unlock();
}

static void beep_task(void *arg) {
    (void)arg;
    mp3_player_stop_audio();
    audio_stop_wav();
    audio_boost(true);                              // full speaker volume, even if muted
    if (!audio_out_open(RATE, 1, 16)) {
        ESP_LOGW(TAG, "speaker busy (recorder open?)");
        audio_boost(false);
        s_stop = true;
        s_task = NULL;
        return;
    }
    bool show = beeper_overlay_enabled();           // decided once per run
    if (show) {
        if (!is_screen_on) screen_set_on(true);     // also leaves low-power mode
        overlay_show();
    }
    ESP_LOGI(TAG, "beeping");
    phone_link_status_changed();                    // phone: "beep": true

    static int16_t buf[CHUNK];
    uint32_t n = 0;
    float phase = 0.f;
    while (!s_stop && (int32_t)(s_deadline_ms - now_ms()) > 0) {
        for (int i = 0; i < CHUNK; i++, n++) {
            uint32_t c = n % CYCLE, k = c / BEEP_STEP, p = c - k * BEEP_STEP;
            float v = 0.f;
            if (k < 3 && p < BEEP_LEN) {
                float a = 1.f;
                if (p < RAMP) a = (float)p / RAMP;
                else if (p > BEEP_LEN - RAMP) a = (float)(BEEP_LEN - p) / RAMP;
                v = (phase < 0.5f ? AMPLITUDE : -AMPLITUDE) * a;
                phase += (float)TONE_HZ / RATE;
                if (phase >= 1.f) phase -= 1.f;
            }
            buf[i] = (int16_t)v;
        }
        if (audio_out_write(buf, sizeof(buf)) < 0) break;
    }
    ESP_LOGI(TAG, "stopped");
    audio_out_release();
    audio_boost(false);                             // back to the user's volume / mute setting
    if (show) overlay_hide();
    s_stop = true;
    s_task = NULL;
    phone_link_status_changed();                    // phone: "beep": false (time-out, tap or button)
}

bool beeper_start(uint32_t seconds) {
    if (seconds == 0) seconds = DEFAULT_S;
    if (seconds > MAX_S) seconds = MAX_S;
    for (int i = 0; i < 30 && s_task && s_stop; i++) vTaskDelay(pdMS_TO_TICKS(10));   // previous run still shutting down
    s_deadline_ms = now_ms() + seconds * 1000u;
    if (s_task) { s_stop = false; return true; }    // already beeping: just extend
    s_stop = false;
    (void)beeper_overlay_enabled();                 // read NVS here: the job's PSRAM stack must not touch flash
    if (media_task_run(beep_task, NULL, 5, &s_task) != pdPASS) { s_stop = true; s_task = NULL; return false; }
    return true;
}

void beeper_stop(void) { s_stop = true; }
bool beeper_active(void) { return s_task != NULL && !s_stop; }
