// File: Smartwatch_OS/main/volume.c
#include "volume.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"

static const char *TAG = "VOLUME";

#define NVS_NAMESPACE   "smartwatch"
#define NVS_KEY_VOLUME  "volume"
#define SAVE_DELAY_MS   1500        // write flash only after the level stops changing

static volatile int      s_pct      = VOLUME_DEFAULT_PCT;
static volatile bool     s_muted    = false;   // not persisted: always boot un-muted
static volatile bool     s_dirty    = false;
static volatile uint32_t s_dirty_ms = 0;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

void volume_init(void) {
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, NVS_KEY_VOLUME, &v) == ESP_OK && v <= 100) s_pct = v;
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Volume restored: %d%%", s_pct);
    esp_register_shutdown_handler(volume_flush);   // esp_restart() (reboot, flash mode, ...) also writes a pending level
}

int  volume_get(void)       { return s_pct; }
bool volume_is_muted(void)  { return s_muted; }

void volume_set(int pct) {
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;
    s_pct   = pct;
    s_muted = false;
    s_dirty = true;
    s_dirty_ms = now_ms();
    audio_apply_volume();
}

int volume_step(int delta_pct) {
    volume_set(s_pct + delta_pct);
    return s_pct;
}

bool volume_toggle_mute(void) {
    s_muted = !s_muted;
    audio_apply_volume();
    return s_muted;
}

uint8_t volume_dac_reg(void) {
    if (s_muted || s_pct <= 0) return 0x00;
    return (uint8_t)(VOLUME_DAC_REG_MIN +
                     ((VOLUME_DAC_REG_MAX - VOLUME_DAC_REG_MIN) * s_pct) / 100);
}

static void save_now(void) {
    s_dirty = false;
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, NVS_KEY_VOLUME, (uint8_t)s_pct);
        nvs_commit(h);
        nvs_close(h);
        ESP_LOGI(TAG, "Volume saved: %d%%", s_pct);
    }
}

void volume_tick(uint32_t now) {
    if (!s_dirty || (uint32_t)(now - s_dirty_ms) < SAVE_DELAY_MS) return;
    save_now();
}

void volume_flush(void) {
    if (s_dirty) save_now();
}
