// File: Smartwatch_OS/main/display_guard.c
#include "display_guard.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "DISP_GUARD";

#define ERR_PATTERN       "spi transmit (queue) color failed"
#define QUIET_BASE_MS     300      // wait this long after the last error before repainting
#define QUIET_MAX_SHIFT   4        // back-off: 300, 600, 1200, 2400, 4800 ms
#define RESET_AFTER_MS    5000     // no errors for this long = healthy again
#define PRINT_EVERY_MS    2000     // at most one raw error line per burst

static vprintf_like_t s_prev_vprintf = NULL;
static volatile uint32_t s_last_err_ms = 0;
static volatile uint32_t s_last_print_ms = 0;
static volatile uint32_t s_total = 0;
static volatile bool     s_pending = false;
static uint32_t          s_heal_streak = 0;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// Log hook: flags the error, lets the first line of a burst through, swallows the rest.
static int guard_vprintf(const char *fmt, va_list args) {
    if (fmt && strstr(fmt, ERR_PATTERN)) {
        uint32_t now = now_ms();
        s_last_err_ms = now;
        s_total++;
        s_pending = true;
        if ((uint32_t)(now - s_last_print_ms) < PRINT_EVERY_MS) return 0;
        s_last_print_ms = now;
    }
    return s_prev_vprintf ? s_prev_vprintf(fmt, args) : vprintf(fmt, args);
}

void display_guard_init(void) {
    if (s_prev_vprintf) return;
    s_prev_vprintf = esp_log_set_vprintf(guard_vprintf);
}

uint32_t display_guard_error_count(void) { return s_total; }

bool display_guard_take_repaint(void) {
    uint32_t now = now_ms();
    if (!s_pending) {
        if (s_heal_streak && (uint32_t)(now - s_last_err_ms) > RESET_AFTER_MS) s_heal_streak = 0;
        return false;
    }
    uint32_t shift = s_heal_streak < QUIET_MAX_SHIFT ? s_heal_streak : QUIET_MAX_SHIFT;
    if ((uint32_t)(now - s_last_err_ms) < ((uint32_t)QUIET_BASE_MS << shift)) return false;   // burst still going

    s_pending = false;
    s_heal_streak++;
    ESP_LOGW(TAG, "panel dropped flushes (%u so far): repainting the whole screen (internal DMA largest block %u)",
             (unsigned)s_total,
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    return true;
}
