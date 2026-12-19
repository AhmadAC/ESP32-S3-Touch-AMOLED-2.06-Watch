// File: Smartwatch_OS/main/notify_dbg.c  (see notify_dbg.h)
#include "notify_dbg.h"

#if NOTIFY_DBG_ENABLED

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <time.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "sdkconfig.h"
#include "sd_card.h"
#include "ancs_client.h"
#include "phone_link.h"
#include "low_power.h"
#include "hardware_button.h"

static const char *TAG = "NDBG";

#define LOG_PATH      SD_MOUNT_POINT "/notify_log.txt"
#define LOG_PATH_OLD  SD_MOUNT_POINT "/notify_log_old.txt"
#define LOG_MAX_BYTES (512 * 1024)
#define LINE_LEN      200
#define RING_LINES    160            // 32 KB in PSRAM
#define HEARTBEAT_MS  30000
#define STACK_BYTES   6144

static char (*s_ring)[LINE_LEN];
static int s_ring_n = 0;
static volatile uint32_t s_head = 0, s_tail = 0, s_dropped = 0;
static SemaphoreHandle_t s_mx;
static TaskHandle_t s_task;
static StaticTask_t s_tcb;
static uint32_t s_last_sd_try_ms = 0;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void push_line(const char *line) {
    if (!s_ring || !s_mx) return;
    if (xSemaphoreTake(s_mx, pdMS_TO_TICKS(20)) != pdTRUE) { s_dropped++; return; }
    if (s_head - s_tail >= (uint32_t)s_ring_n) { s_tail++; s_dropped++; }          // full: overwrite the oldest
    strlcpy(s_ring[s_head % (uint32_t)s_ring_n], line, LINE_LEN);
    s_head++;
    xSemaphoreGive(s_mx);
    if (s_task) xTaskNotifyGive(s_task);
}

static void vlog(const char *fmt, va_list ap) {
    char msg[LINE_LEN - 40], line[LINE_LEN];
    vsnprintf(msg, sizeof(msg), fmt, ap);
    uint64_t us = (uint64_t)esp_timer_get_time();
    const char *task = pcTaskGetName(NULL);
    snprintf(line, sizeof(line), "[%7u.%03u] %-9.9s %s", (unsigned)(us / 1000000ULL), (unsigned)((us / 1000ULL) % 1000ULL),
             task ? task : "?", msg);
    push_line(line);
}

void ndbg(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vlog(fmt, ap);
    va_end(ap);
}

void ndbg_hex(const char *label, const uint8_t *d, size_t n) {
    char b[3 * 24 + 8];
    size_t m = n > 24 ? 24 : n, o = 0;
    for (size_t i = 0; i < m; i++) o += (size_t)snprintf(b + o, sizeof(b) - o, "%02X ", d[i]);
    b[o] = 0;
    ndbg("%s (%u bytes): %s%s", label, (unsigned)n, b, n > m ? "..." : "");
}

// ---- writer -----------------------------------------------------------------------------------------------------
static void wall_clock(char *out, size_t cap) {
    time_t t = time(NULL);
    struct tm tm;
    localtime_r(&t, &tm);
    if (tm.tm_year + 1900 >= 2024) strftime(out, cap, "%Y-%m-%d %H:%M:%S", &tm);
    else snprintf(out, cap, "clock not set yet");
}

static bool sd_ready(void) {
    if (sd_card_usb_active()) return false;
    if (sd_card_is_mounted()) return true;
    uint32_t n = now_ms();
    if (n - s_last_sd_try_ms < 30000 && s_last_sd_try_ms) return false;
    s_last_sd_try_ms = n ? n : 1;
    return sd_card_mount();
}

static void rotate_if_big(void) {
    struct stat st;
    if (stat(LOG_PATH, &st) == 0 && st.st_size > LOG_MAX_BYTES) {
        remove(LOG_PATH_OLD);
        rename(LOG_PATH, LOG_PATH_OLD);
    }
}

// Returns true when everything pending was written (or nothing was pending).
static bool drain(void) {
    if (s_head == s_tail) return true;
    if (!sd_ready()) return false;
    rotate_if_big();
    FILE *f = fopen(LOG_PATH, "a");
    if (!f) return false;
    char hdr[LINE_LEN];
    if (s_dropped) {
        uint32_t d = s_dropped; s_dropped = 0;
        snprintf(hdr, sizeof(hdr), "           ... %u log lines lost (ring full / SD not ready) ...\n", (unsigned)d);
        fputs(hdr, f);
    }
    for (int guard = 0; guard < RING_LINES * 2; guard++) {
        char line[LINE_LEN];
        if (xSemaphoreTake(s_mx, pdMS_TO_TICKS(50)) != pdTRUE) break;
        bool have = (s_head != s_tail);
        if (have) { strlcpy(line, s_ring[s_tail % (uint32_t)s_ring_n], sizeof(line)); s_tail++; }
        xSemaphoreGive(s_mx);
        if (!have) break;
        fputs(line, f);
        fputc('\n', f);
    }
    int rc = fclose(f);                               // f_close flushes + syncs the FAT
    return rc == 0;
}

static void banner(void) {
    char w[24];
    wall_clock(w, sizeof(w));
    ndbg("==== BOOT  wall clock: %s  reset reason: %d  idf: %s  built: %s %s ====", w, (int)esp_reset_reason(),
         esp_get_idf_version(), __DATE__, __TIME__);
    ndbg("cfg: nimble_mem_external=%d modem_sleep=%d ble_max_act=%d cpu_pm=%d perf_opt=%d spiram_wifi_lwip=%d",
#ifdef CONFIG_BT_NIMBLE_MEM_ALLOC_MODE_EXTERNAL
         1,
#else
         0,
#endif
#ifdef CONFIG_BT_CTRL_MODEM_SLEEP
         1,
#else
         0,
#endif
#ifdef CONFIG_BT_CTRL_BLE_MAX_ACT
         CONFIG_BT_CTRL_BLE_MAX_ACT,
#else
         -1,
#endif
#ifdef CONFIG_PM_ENABLE
         1,
#else
         0,
#endif
#ifdef CONFIG_COMPILER_OPTIMIZATION_PERF
         1,
#else
         0,
#endif
#ifdef CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP
         1
#else
         0
#endif
    );
}

static void heartbeat(void) {
    char w[24];
    wall_clock(w, sizeof(w));
    ndbg("HB %s | bt_pref=%d ble_up=%d phone_conn=%d ancs=\"%s\" | screen=%d lowpwr=%d psave=%d eco=%d | "
         "heap int free=%u min=%u largest=%u psram=%u | sd=%d",
         w, phone_link_bt_enabled(), phone_link_ble_up(), phone_link_ble_connected(), ancs_status(), (int)is_screen_on,
         low_power_active(), power_saving_enabled(), phone_link_eco_enabled(),
         (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
         (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
         (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
         (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), (int)sd_card_is_mounted());
}

static void writer(void *arg) {
    (void)arg;
    uint32_t next_hb = now_ms() + 5000;
    banner();
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000));
        if ((int32_t)(now_ms() - next_hb) >= 0) { next_hb = now_ms() + HEARTBEAT_MS; heartbeat(); }
        vTaskDelay(pdMS_TO_TICKS(300));                 // let a burst of lines arrive, then write them in one go
        if (!drain()) vTaskDelay(pdMS_TO_TICKS(1500));
    }
}

void notify_dbg_init(void) {
    if (s_mx) return;
    s_ring_n = RING_LINES;
    s_ring = heap_caps_calloc((size_t)s_ring_n, LINE_LEN, MALLOC_CAP_SPIRAM);
    if (!s_ring) { s_ring_n = 24; s_ring = calloc((size_t)s_ring_n, LINE_LEN); }
    s_mx = xSemaphoreCreateMutex();
    if (!s_ring || !s_mx) { ESP_LOGE(TAG, "out of memory, notification log disabled"); s_mx = NULL; return; }
    // The task stack goes to PSRAM (internal RAM is nearly full while Bluetooth runs). The task only does SD / FatFs I/O.
    StackType_t *stk = heap_caps_malloc(STACK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (stk) s_task = xTaskCreateStatic(writer, "ndbg_wr", STACK_BYTES / sizeof(StackType_t), NULL, 1, stk, &s_tcb);
    else if (xTaskCreate(writer, "ndbg_wr", 4096, NULL, 1, &s_task) != pdPASS) s_task = NULL;
    ESP_LOGI(TAG, "notification log -> %s (%s)", LOG_PATH, s_task ? "running" : "task failed");
}

#endif
