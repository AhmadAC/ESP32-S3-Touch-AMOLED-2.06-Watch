// File: Smartwatch_OS/main/display_brightness.c
#include "display_brightness.h"
#include <stddef.h>
#include <stdint.h>
#include "bsp/esp-bsp.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "nvs.h"

static const char *TAG = "BRIGHT";

// The BSP's bsp_display_brightness_set(int percent) is referenced through a *weak* alias with a private C name.
// Same linker symbol, but no prototype clash with the BSP header, and a BSP version without the function still
// builds (the phone app then gets an error instead of the firmware failing to link).
extern int bsp_brightness_weak(int percent) __asm__("bsp_display_brightness_set") __attribute__((weak));

static volatile int s_pct = BRIGHTNESS_DEFAULT;
static esp_timer_handle_t s_save_timer = NULL;
static volatile bool s_dirty = false;

static int clamp_pct(int p) {
    if (p < BRIGHTNESS_MIN) return BRIGHTNESS_MIN;
    if (p > BRIGHTNESS_MAX) return BRIGHTNESS_MAX;
    return p;
}

// Optional BSP extension (see bsp_patch/): puts the SH8601 panel into sleep-in (0x28 + 0x10) / sleep-out (0x11 + 0x29).
// Weak, so the firmware still links and runs (panel just stays awake at brightness 0) with the stock BSP.
extern int bsp_panel_sleep_weak(bool sleep) __asm__("bsp_display_sleep") __attribute__((weak));
#define PANEL_SLEEP_ENABLE 1
static bool s_panel_asleep = false;

void brightness_panel_sleep(bool sleep) {
#if PANEL_SLEEP_ENABLE
    if (!bsp_panel_sleep_weak || sleep == s_panel_asleep) return;
    if (bsp_panel_sleep_weak(sleep) == 0) {
        s_panel_asleep = sleep;
        ESP_LOGI(TAG, "panel %s", sleep ? "sleep-in" : "sleep-out");
    } else {
        ESP_LOGW(TAG, "panel %s failed", sleep ? "sleep-in" : "sleep-out");
    }
#else
    (void)sleep;
#endif
}

bool brightness_supported(void) { return bsp_brightness_weak != NULL; }

static bool apply(int pct) {
    if (!bsp_brightness_weak) return false;
    return bsp_brightness_weak(pct) == 0;     // ESP_OK
}

static void save_now(void) {
    nvs_handle_t h;
    if (nvs_open("smartwatch", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "bright", (uint8_t)s_pct);
        nvs_commit(h);
        nvs_close(h);
        s_dirty = false;
    }
}

void brightness_flush(void) {
    if (s_dirty) save_now();
}

static void save_timer_cb(void *arg) {
    (void)arg;
    if (s_dirty) save_now();
}

// NVS survives a reflash of the app, so a level saved by an older firmware (default was 100 %) would otherwise
// stay. BRIGHT_SCHEMA marks "this firmware's 25 % default has been applied": the first boot with it resets the
// saved level to BRIGHTNESS_DEFAULT once; after that the level chosen on the watch / phone app is remembered.
#define BRIGHT_SCHEMA 1

void brightness_init(void) {
    uint8_t v = BRIGHTNESS_DEFAULT, schema = 0;
    nvs_handle_t h;
    if (nvs_open("smartwatch", NVS_READWRITE, &h) == ESP_OK) {
        nvs_get_u8(h, "bright", &v);
        nvs_get_u8(h, "bright_v", &schema);
        if (schema != BRIGHT_SCHEMA) {
            v = BRIGHTNESS_DEFAULT;
            nvs_set_u8(h, "bright", v);
            nvs_set_u8(h, "bright_v", BRIGHT_SCHEMA);
            nvs_commit(h);
        }
        nvs_close(h);
    }
    s_pct = clamp_pct((int)v);
    const esp_timer_create_args_t a = { .callback = save_timer_cb, .name = "bright_save" };
    if (esp_timer_create(&a, &s_save_timer) != ESP_OK) s_save_timer = NULL;
    esp_register_shutdown_handler(brightness_flush);   // esp_restart() also writes a level changed in the last 1.5 s
    ESP_LOGI(TAG, "saved brightness %d%% (BSP brightness %s)", s_pct, brightness_supported() ? "available" : "NOT available");
}

int brightness_get(void) { return s_pct; }

bool brightness_set(int percent, bool save) {
    int p = clamp_pct(percent);
    s_pct = p;
    bool ok = apply(p);
    if (save) {
        s_dirty = true;
        if (s_save_timer) {                   // debounce: a slider drag sends many values, flash is written once
            esp_timer_stop(s_save_timer);
            esp_timer_start_once(s_save_timer, 1500 * 1000);
        } else {
            save_now();
        }
    }
    if (!ok) ESP_LOGW(TAG, "brightness %d%% not applied (%s)", p, brightness_supported() ? "BSP call failed" : "no BSP support");
    return ok;
}

void brightness_preview(int percent) {
    apply(clamp_pct(percent));
}

void brightness_backlight_on(void) {
    brightness_panel_sleep(false);             // no-op unless asleep; must precede any drawing
    bsp_display_backlight_on();                // the BSP switches the panel on at 100 %
    apply(s_pct);                              // ...then bring it back to the chosen level (25 % by default)
}

void brightness_backlight_off(void) {
    bsp_display_backlight_off();
    brightness_panel_sleep(true);              // brightness 0 first, then DISPOFF + sleep-in
}
