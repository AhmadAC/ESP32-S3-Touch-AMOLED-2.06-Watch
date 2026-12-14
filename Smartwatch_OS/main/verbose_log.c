// File: Smartwatch_OS/main/verbose_log.c
#include "verbose_log.h"

#if VERBOSE_LOG_ENABLED

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_chip_info.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "low_power.h"

static const char *TAG = "VLOG";

// ---------------------------------------------------------------------------
// Crash breadcrumbs (RTC memory is kept across a panic / watchdog reboot)
// ---------------------------------------------------------------------------
#define CRUMB_COUNT   10
#define CRUMB_LEN     96
#define CRUMB_MAGIC   0xB1AC0DE5u

typedef struct {
    uint32_t magic;
    uint32_t next;                        // total number of crumbs written since power-up
    uint32_t stamp_ms[CRUMB_COUNT];
    char     text[CRUMB_COUNT][CRUMB_LEN];
} crumbs_t;

static RTC_NOINIT_ATTR crumbs_t s_crumbs;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void crumbs_reset(void) {
    memset(&s_crumbs, 0, sizeof(s_crumbs));
    s_crumbs.magic = CRUMB_MAGIC;
}

static void crumb_add(const char *msg) {
    if (s_crumbs.magic != CRUMB_MAGIC) return;
    uint32_t slot = s_crumbs.next % CRUMB_COUNT;
    strlcpy(s_crumbs.text[slot], msg, CRUMB_LEN);
    s_crumbs.stamp_ms[slot] = now_ms();
    s_crumbs.next++;
}

static const char *reset_reason_text(esp_reset_reason_t r) {
    switch (r) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "external pin";
    case ESP_RST_SW:        return "software restart (esp_restart)";
    case ESP_RST_PANIC:     return "PANIC (exception / abort)";
    case ESP_RST_INT_WDT:   return "interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "task watchdog";
    case ESP_RST_WDT:       return "other watchdog";
    case ESP_RST_DEEPSLEEP: return "deep sleep wake";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (supply dipped)";
    case ESP_RST_SDIO:      return "SDIO";
    case ESP_RST_USB:       return "USB";
    case ESP_RST_JTAG:      return "JTAG";
    case ESP_RST_EFUSE:     return "efuse error";
    case ESP_RST_PWR_GLITCH:return "power glitch";
    case ESP_RST_CPU_LOCKUP:return "CPU lockup";
    default:                return "unknown";
    }
}

static bool reset_was_crash(esp_reset_reason_t r) {
    return r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT ||
           r == ESP_RST_WDT || r == ESP_RST_BROWNOUT || r == ESP_RST_CPU_LOCKUP;
}

static void crumbs_print_and_reset(esp_reset_reason_t r) {
    bool valid = (s_crumbs.magic == CRUMB_MAGIC);
    if (reset_was_crash(r) && valid && s_crumbs.next > 0) {
        uint32_t total = s_crumbs.next;
        uint32_t shown = total < CRUMB_COUNT ? total : CRUMB_COUNT;
        ESP_LOGE(TAG, "==================== PREVIOUS RUN ENDED IN A CRASH ====================");
        ESP_LOGE(TAG, "reset reason: %s", reset_reason_text(r));
        ESP_LOGE(TAG, "last %u breadcrumbs, oldest first (time = ms since that boot):", (unsigned)shown);
        for (uint32_t i = total - shown; i < total; i++) {
            uint32_t slot = i % CRUMB_COUNT;
            ESP_LOGE(TAG, "  #%u @%u ms: %s", (unsigned)i, (unsigned)s_crumbs.stamp_ms[slot], s_crumbs.text[slot]);
        }
        ESP_LOGE(TAG, "the crash happened after the last breadcrumb above and before the next step");
        ESP_LOGE(TAG, "========================================================================");
    }
    crumbs_reset();
}

// ---------------------------------------------------------------------------
// Public helpers
// ---------------------------------------------------------------------------
void vlog_trace(const char *tag, const char *fmt, ...) {
    char buf[CRUMB_LEN + 64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    crumb_add(buf);
    ESP_LOGI(tag ? tag : TAG, "[trace] %s", buf);
}

void vlog_heap(const char *tag, const char *where) {
    ESP_LOGI(tag ? tag : TAG, "[heap] %s: internal free %u (largest %u, DMA largest %u, min ever %u) | PSRAM free %u (largest %u)",
             where ? where : "",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
}

// ---------------------------------------------------------------------------
// Banner + periodic status
// ---------------------------------------------------------------------------
static esp_reset_reason_t s_reason;

static void print_banner(const char *when) {
    esp_chip_info_t ci;
    esp_chip_info(&ci);
    ESP_LOGI(TAG, "---------------- SYSTEM INFO (%s) ----------------", when);
    ESP_LOGI(TAG, "ESP-IDF %s | chip %d cores, revision %d.%d | uptime %u ms",
             esp_get_idf_version(), (int)ci.cores, (int)(ci.revision / 100), (int)(ci.revision % 100),
             (unsigned)now_ms());
    ESP_LOGI(TAG, "last reset: %s", reset_reason_text(s_reason));
    vlog_heap(TAG, "now");
}

static const char *state_text(eTaskState s) {
    switch (s) {
    case eRunning:   return "running";
    case eReady:     return "ready";
    case eBlocked:   return "blocked";
    case eSuspended: return "suspended";
    case eDeleted:   return "deleted";
    default:         return "?";
    }
}

static void print_status(void) {
    ESP_LOGI(TAG, "---------------- STATUS @%u ms ----------------", (unsigned)now_ms());
    vlog_heap(TAG, "status");
#if (configUSE_TRACE_FACILITY == 1)
    UBaseType_t n = uxTaskGetNumberOfTasks();
    TaskStatus_t *st = (TaskStatus_t *)heap_caps_malloc(n * sizeof(TaskStatus_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (st) {
        n = uxTaskGetSystemState(st, n, NULL);
        ESP_LOGI(TAG, "%u tasks (stack_min_free = smallest amount of stack ever left, bytes):", (unsigned)n);
        for (UBaseType_t i = 0; i < n; i++) {
            ESP_LOGI(TAG, "  task %-16s prio %2u  %-9s stack_min_free %u",
                     st[i].pcTaskName, (unsigned)st[i].uxCurrentPriority, state_text(st[i].eCurrentState),
                     (unsigned)st[i].usStackHighWaterMark);
        }
        heap_caps_free(st);
    }
#else
    ESP_LOGI(TAG, "%u tasks (enable CONFIG_FREERTOS_USE_TRACE_FACILITY for the per-task list)",
             (unsigned)uxTaskGetNumberOfTasks());
#endif
}

static void vlog_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(4000));          // the flasher terminal connects after boot: repeat the banner
    print_banner("repeat after boot");
    print_status();
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(VLOG_STATUS_PERIOD_MS));
        // ~25 UART lines + a heap allocation every 15 s kept the CPU out of light sleep (1.2 % CPU in the battery log).
        // Nobody reads the console with the display off, so the status block waits for low-power mode to end.
        if (!low_power_active()) print_status();
    }
}

static void set_levels(void) {
    // Application tags: everything including debug. System components stay at their normal
    // level so the 115200 baud UART is not flooded (a blocked UART slows the whole watch).
    static const char *app_tags[] = {
        "SmartwatchOS", "FILE_EXPLORER", "FILE_BROWSER", "IMG_VIEW", "IMG_CORE", "IMG_JPEG", "MP3",
        "SD_CARD", "HW_BUTTON", "VOLUME", "DISP_MEM", "DISP_GUARD", "CAMERA_RECV", "CAM_BLE",
        "WiFi_App", "RTC_CLOCK", "UI",
    };
    for (size_t i = 0; i < sizeof(app_tags) / sizeof(app_tags[0]); i++) esp_log_level_set(app_tags[i], ESP_LOG_DEBUG);
}

void verbose_log_init(void) {
    s_reason = esp_reset_reason();
    set_levels();
    ESP_LOGI(TAG, "================ Smartwatch OS verbose log ================");
    print_banner("boot");
    crumbs_print_and_reset(s_reason);
    crumb_add("boot: verbose_log_init done");
    xTaskCreate(vlog_task, "vlog", 4096, NULL, 1, NULL);
}

#endif // VERBOSE_LOG_ENABLED
