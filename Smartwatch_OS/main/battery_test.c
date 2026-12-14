// File: Smartwatch_OS/main/battery_test.c
#include "battery_test.h"
#include "battery.h"
#include "sd_card.h"
#include "low_power.h"
#include "hardware_button.h"
#include "phone_link.h"
#include "wifi_app.h"
#include "mp3_player.h"
#include "display_brightness.h"
#include "ui_app.h"

#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/stat.h>

static const char *TAG = "BATT_TEST";

#define DIR_PATH      SD_MOUNT_POINT "/BATTERY"
#define PM_TMP        DIR_PATH "/PM.TMP"
#define NVS_NS        "batt_test"
#define SAMPLE_MS     60000
#define LOW_SAMPLE_MS 20000     // near empty: log more often so the end is caught
#define LOW_MV        3400
#define SETTLE_MS     20000
#define MEASURE_MS    90000
#define LOCKS_EVERY   10        // samples between lock / task dumps
#define REGS_EVERY    30        // samples between PMU register dumps

static TaskHandle_t          s_task = NULL;
static volatile bool         s_stop = false;
static battery_test_status_t s_st   = { .sleep_as_is = -1, .sleep_bt_off = -1 };
static const char           *s_phase = "drain";
static int64_t               s_prev_sleep_us = -1, s_prev_wall_us = 0;

// ---- NVS ------------------------------------------------------------------------------------------------------
static uint32_t nv_get(const char *key) {
    uint32_t v = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) { nvs_get_u32(h, key, &v); nvs_close(h); }
    return v;
}

static void nv_set(const char *key, uint32_t v) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) { nvs_set_u32(h, key, v); nvs_commit(h); nvs_close(h); }
}

// ---- files: opened and closed for every write, so nothing is lost when the battery dies -------------------------
static FILE *log_open(const char *ext) {
    if (sd_card_usb_active() || !sd_card_mount()) { strcpy(s_st.error, "SD card not available"); return NULL; }
    mkdir(DIR_PATH, 0775);
    char path[64];
    snprintf(path, sizeof(path), DIR_PATH "/TEST%03d.%s", s_st.number, ext);
    FILE *f = fopen(path, "a");
    if (!f) strcpy(s_st.error, "cannot write to SD card");
    else s_st.error[0] = 0;
    return f;
}

static void time_text(char *out, size_t n) {
    time_t now = time(NULL);
    struct tm t;
    localtime_r(&now, &t);
    strftime(out, n, "%Y-%m-%d %H:%M:%S", &t);
}

static void event(const char *what) {
    ESP_LOGI(TAG, "%s", what);
    FILE *f = log_open("TXT");
    if (!f) return;
    char ts[24];
    time_text(ts, sizeof(ts));
    fprintf(f, "[%s up=%llds] %s\n", ts, (long long)(esp_timer_get_time() / 1000000), what);
    fclose(f);
}

// ---- diagnostics ----------------------------------------------------------------------------------------------
static int read_mv(void) {
    int v[5];
    for (int i = 0; i < 5; i++) v[i] = (int)(axp2101_get_voltage() * 1000.0f + 0.5f);
    for (int i = 1; i < 5; i++) {
        int k = v[i], j = i - 1;
        while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; }
        v[j + 1] = k;
    }
    return v[2];
}

static void dump_regs(void) {
    FILE *f = log_open("TXT");
    if (!f) return;
    fprintf(f, "--- AXP2101 registers 0x00-0xAF ---\n");
    for (int base = 0; base < 0xB0; base += 16) {
        uint8_t b[16];
        fprintf(f, "%02X:", base);
        if (axp2101_read_regs((uint8_t)base, b, sizeof(b))) {
            for (int i = 0; i < 16; i++) fprintf(f, " %02X", b[i]);
        } else {
            fprintf(f, " read failed");
        }
        fprintf(f, "\n");
    }
    fclose(f);
}

static void dump_locks_and_tasks(void) {
    FILE *f = log_open("TXT");
    if (!f) return;
    char ts[24];
    time_text(ts, sizeof(ts));
    fprintf(f, "--- power management locks, %s, up=%llds ---\n", ts, (long long)(esp_timer_get_time() / 1000000));
    esp_pm_dump_locks(f);
#if CONFIG_FREERTOS_USE_TRACE_FACILITY
    UBaseType_t n = uxTaskGetNumberOfTasks() + 4;
    TaskStatus_t *t = heap_caps_malloc(n * sizeof(*t), MALLOC_CAP_SPIRAM);
    if (t) {
        n = uxTaskGetSystemState(t, n, NULL);
        fprintf(f, "--- tasks: name, CPU time since boot (us), free stack ---\n");
        for (UBaseType_t i = 0; i < n; i++) {
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            unsigned long long run = (unsigned long long)t[i].ulRunTimeCounter;
#else
            unsigned long long run = 0;
#endif
            fprintf(f, "%-16s %llu %u\n", t[i].pcTaskName, run, (unsigned)t[i].usStackHighWaterMark);
        }
        heap_caps_free(t);
    }
#endif
    fclose(f);
}

// One read of the power-management statistics (needs CONFIG_PM_PROFILING):
//   sleep_us = total time in light sleep since boot (the "SLEEP" row; the row is missing while light sleep is switched
//              off, e.g. during a phone transfer: -1),
//   wakes    = how many times CPU core 0 left idle since boot (Total_count of the "rtos0" lock). A quiet watch with the
//              display off should wake a few dozen times per second at most; the first battery test showed ~1020.
static bool pm_snapshot(int64_t *sleep_us, int64_t *wakes, int64_t *entries) {
    *sleep_us = -1;
    *wakes = -1;
    *entries = -1;
    FILE *f = fopen(PM_TMP, "w+");
    if (!f) return false;
    esp_pm_dump_locks(f);
    rewind(f);
    char line[128];
    while (fgets(line, sizeof(line), f)) {
        if (strncmp(line, "SLEEP", 5) == 0) {
            const char *p = strchr(line, 'M');          // "SLEEP     40 M        <time us>  <pct>%"
            if (p) *sleep_us = strtoll(p + 1, NULL, 10);
        } else if (strncmp(line, "light_sleep_counts:", 19) == 0) {   // times esp_light_sleep_start() really ran
            *entries = strtoll(line + 19, NULL, 10);
        } else if (strncmp(line, "rtos0", 5) == 0) {    // "rtos0   CPU_FREQ_MAX   0   1   <count>   <time us>   <pct> %"
            char name[16], type[32];
            int arg, active;
            long long cnt;
            if (sscanf(line, "%15s %31s %d %d %lld", name, type, &arg, &active, &cnt) == 5) *wakes = cnt;
        }
    }
    fclose(f);
    return true;
}

static int64_t s_prev_wakes = -1, s_prev_wakes_wall = 0;
static int64_t s_prev_entries = -1;
static int     s_sleeps_per_s = -1;                 // REAL light-sleep entries per second (0 = the CPU never slept)
static int     s_wakes_per_s = -1;                  // result of the last sleep_pct_since_last()

// % of the time since the previous call that was spent in light sleep, -1 = unknown. Also fills s_wakes_per_s.
// A missing SLEEP row no longer throws the previous reading away: the next sample then covers the longer window.
static int sleep_pct_since_last(void) {
    int64_t s, k, e;
    pm_snapshot(&s, &k, &e);
    int64_t w = esp_timer_get_time();
    int pct = -1;
    s_wakes_per_s = -1;
    s_sleeps_per_s = -1;
    if (s >= 0 && s_prev_sleep_us >= 0 && w > s_prev_wall_us && s >= s_prev_sleep_us) {
        pct = (int)((s - s_prev_sleep_us) * 100 / (w - s_prev_wall_us));
        if (pct > 100) pct = 100;
    }
    if (k >= 0 && s_prev_wakes >= 0 && w > s_prev_wakes_wall && k >= s_prev_wakes)
        s_wakes_per_s = (int)((k - s_prev_wakes) * 1000000LL / (w - s_prev_wakes_wall));
    if (e >= 0 && s_prev_entries >= 0 && w > s_prev_wakes_wall && e >= s_prev_entries)
        s_sleeps_per_s = (int)((e - s_prev_entries) * 1000000LL / (w - s_prev_wakes_wall));
    if (e >= 0) s_prev_entries = e;
    if (s >= 0) { s_prev_sleep_us = s; s_prev_wall_us = w; }
    if (k >= 0) { s_prev_wakes = k; s_prev_wakes_wall = w; }
    return pct;
}

// CPU time of the LVGL task since the previous call, in 0.1 % of the wall time (-1 = unknown). With the display off and
// low-power mode working this must be 0; the first battery test had it at 3.3 % for hours.
static int64_t s_prev_lvgl_run = -1, s_prev_lvgl_wall = 0;
static int lvgl_cpu_permille(void) {
#if CONFIG_FREERTOS_USE_TRACE_FACILITY && CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    TaskHandle_t h = xTaskGetHandle("taskLVGL");
    if (!h) return -1;
    TaskStatus_t ti;
    vTaskGetInfo(h, &ti, pdFALSE, eRunning);
    int64_t run = (int64_t)ti.ulRunTimeCounter, wall = esp_timer_get_time();
    int r = -1;
    if (s_prev_lvgl_run >= 0 && wall > s_prev_lvgl_wall && run >= s_prev_lvgl_run)
        r = (int)((run - s_prev_lvgl_run) * 1000 / (wall - s_prev_lvgl_wall));
    s_prev_lvgl_run = run;
    s_prev_lvgl_wall = wall;
    return r;
#else
    return -1;
#endif
}

static int sample(void) {
    uint8_t st[2] = { 0, 0 };
    axp2101_read_regs(0x00, st, 2);
    int mv = read_mv();
    int sleep_pct = sleep_pct_since_last();
    int wakes = s_wakes_per_s;
    int lvgl = lvgl_cpu_permille();
    FILE *f = log_open("CSV");
    if (!f) return mv;
    if (ftell(f) == 0) {
        fprintf(f, "n,time,uptime_s,phase,vbat_mv,curve_pct,shown_pct,gauge_pct,status1,status2,usb,charging,"
                   "screen_on,low_power,power_saving,bt_on,bt_connected,wifi,music,phone_busy,light_sleep_pct,"
                   "heap_int,heap_int_min,heap_psram,wakeups_per_s,lvgl_cpu_pct,lvgl_suspended,real_sleeps_per_s\n");
    }
    char ts[24];
    time_text(ts, sizeof(ts));
    int usb = (st[0] & 0x20) != 0;
    fprintf(f, "%d,%s,%lld,%s,%d,%d,%d,%d,0x%02X,0x%02X,%d,%d,%d,%d,%d,%d,%d,%s,%d,%d,%d,%u,%u,%u,%d,%d.%d,%d,%d\n",
            s_st.samples++, ts, (long long)(esp_timer_get_time() / 1000000), s_phase, mv,
            battery_voltage_to_percent(mv / 1000.0f), battery_percent_shown(), axp2101_get_gauge_percentage(),
            st[0], st[1], usb, usb && ((st[1] >> 5) & 7) == 1,
            is_screen_on, low_power_active(), power_saving_enabled(),
            phone_link_bt_enabled(), phone_link_ble_connected(), wifi_app_link_state_str(),
            mp3_player_is_playing(), phone_link_busy(), sleep_pct,
            (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
            (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
            (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
            wakes, lvgl < 0 ? -1 : lvgl / 10, lvgl < 0 ? 0 : lvgl % 10, low_power_lvgl_suspended(), s_sleeps_per_s);
    fclose(f);
    return mv;
}

static const char *reset_name(void) {
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "power on";
    case ESP_RST_SW:       return "software restart";
    case ESP_RST_PANIC:    return "CRASH (panic)";
    case ESP_RST_INT_WDT:  return "CRASH (interrupt watchdog)";
    case ESP_RST_TASK_WDT: return "CRASH (task watchdog)";
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_USB:      return "USB reset";
    default:               return "other";
    }
}

static void write_header(bool resume) {
    FILE *f = log_open("TXT");
    if (!f) return;
    char ts[24];
    time_text(ts, sizeof(ts));
    uint8_t pw[5] = { 0 };
    axp2101_read_regs(0x20, pw, sizeof(pw));
    fprintf(f, "\n===== %s TEST%03d, watch time %s =====\n", resume ? "REBOOTED during" : "START of", s_st.number, ts);
    fprintf(f, "firmware %s %s, IDF %s\n", __DATE__, __TIME__, esp_get_idf_version());
    fprintf(f, "ESP reset reason: %s (%d)\n", reset_name(), (int)esp_reset_reason());
    fprintf(f, "PMU power-on source 0x%02X, power-off source 0x%02X, power-off voltage reg 0x%02X\n", pw[0], pw[1], pw[4]);
    fprintf(f, "battery %d mV, USB %s\n", read_mv(), axp2101_is_vbus_good() ? "connected" : "not connected");
    fprintf(f, "power saving %d, BT %d, BT saver %d, BT connected %d, Wi-Fi %s, charge screen %d, "
               "screen timeout %d s, brightness %d%%\n",
            power_saving_enabled(), phone_link_bt_enabled(), phone_link_eco_enabled(), phone_link_ble_connected(),
            wifi_app_link_state_str(), charge_screen_enabled(), ui_screen_timeout_get(), brightness_get());
    fprintf(f, "build: CPU %d MHz", CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
#if CONFIG_PM_ENABLE
    fprintf(f, ", PM");
#endif
#if CONFIG_FREERTOS_USE_TICKLESS_IDLE
    fprintf(f, ", tickless");
#endif
#if CONFIG_PM_PROFILING
    fprintf(f, ", PM profiling");
#endif
#if CONFIG_BT_CTRL_MODEM_SLEEP
    fprintf(f, ", BT modem sleep");
#else
    fprintf(f, ", NO BT modem sleep");
#endif
#if CONFIG_BT_CTRL_MAIN_XTAL_PU_DURING_LIGHT_SLEEP
    fprintf(f, ", XTAL on in light sleep");
#endif
    fprintf(f, "\n");
    fclose(f);
    dump_regs();
    dump_locks_and_tasks();
}

// ---- the task -------------------------------------------------------------------------------------------------
static bool pause_ms(uint32_t ms) {                 // false = Stop was pressed
    if (!s_stop) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ms));
    return !s_stop;
}

static void bt_switch(bool on) {
    for (int i = 0; i < 40 && phone_link_bt_busy(); i++) vTaskDelay(pdMS_TO_TICKS(250));
    phone_link_bt_set(on);
    for (int i = 0; i < 40 && phone_link_bt_busy(); i++) vTaskDelay(pdMS_TO_TICKS(250));
}

// Measure how much of the time the chip really sleeps over MEASURE_MS. false = stopped.
static bool measure(const char *phase, int *result) {
    s_phase = phase;
    if (!pause_ms(SETTLE_MS)) return false;
    sample();                                       // start of the window
    bool disturbed = is_screen_on;
    if (!pause_ms(MEASURE_MS)) return false;
    disturbed |= is_screen_on;
    int64_t from_sleep = s_prev_sleep_us, from_wall = s_prev_wall_us;
    sample();                                       // end of the window
    if (from_sleep >= 0 && s_prev_sleep_us >= from_sleep && s_prev_wall_us > from_wall)
        *result = (int)((s_prev_sleep_us - from_sleep) * 100 / (s_prev_wall_us - from_wall));
    char msg[96];
    snprintf(msg, sizeof(msg), "quick check %s: light sleep %d%%%s", phase, *result,
             disturbed ? " (screen was on: not reliable)" : "");
    event(msg);
    dump_locks_and_tasks();
    return true;
}

static void test_task(void *arg) {
    bool resume = (bool)(intptr_t)arg;
    s_prev_sleep_us = -1;
    write_header(resume);

    if (!resume) {
        s_st.quick_check = true;
        if (measure("as_is", &s_st.sleep_as_is) && phone_link_bt_enabled()) {
            nv_set("bt_restore", 1);                // switch it back even if the watch dies in between
            bt_switch(false);
            measure("bt_off", &s_st.sleep_bt_off);
            bt_switch(true);
            nv_set("bt_restore", 0);
            event(phone_link_bt_enabled() ? "Bluetooth switched back on" : "Bluetooth FAILED to switch back on");
        }
        s_st.quick_check = false;
    }

    s_phase = "drain";
    int n = 0;
    while (!s_stop) {
        int mv = sample();
        if (resume && axp2101_is_vbus_good()) {
            event("rebooted on USB power: the test is over");
            break;
        }
        if (++n % LOCKS_EVERY == 0) dump_locks_and_tasks();
        if (n % REGS_EVERY == 0) dump_regs();
        if (!pause_ms(mv > 0 && mv < LOW_MV ? LOW_SAMPLE_MS : SAMPLE_MS)) break;
    }

    if (s_stop) { sample(); dump_locks_and_tasks(); event("stopped by user"); }
    remove(PM_TMP);
    nv_set("running", 0);
    s_st.running = false;
    s_st.quick_check = false;
    s_task = NULL;
    vTaskDelete(NULL);
}

static bool spawn(bool resume) {
    s_stop = false;
    s_st.running = true;
    // internal-RAM stack on purpose: this task writes NVS (flash), which a PSRAM stack must not do
    if (xTaskCreate(test_task, "batt_test", 6144, (void *)(intptr_t)resume, 2, &s_task) != pdPASS) {
        s_task = NULL;
        s_st.running = false;
        return false;
    }
    return true;
}

const char *battery_test_start(void) {
    if (s_task) return "A test is already running";
    if (axp2101_is_vbus_good()) return "Unplug the USB cable first";
    if (!axp2101_is_battery_present()) return "No battery detected";
    if (sd_card_usb_active() || !sd_card_mount()) return "Insert an SD card";

    s_st.number = (int)nv_get("num") + 1;
    s_st.samples = 0;
    s_st.sleep_as_is = s_st.sleep_bt_off = -1;
    s_st.error[0] = 0;
    FILE *f = log_open("TXT");
    if (!f) return "Cannot write to the SD card";
    fclose(f);
    nv_set("num", (uint32_t)s_st.number);
    nv_set("running", 1);
    if (!spawn(false)) { nv_set("running", 0); return "Not enough memory"; }
    return NULL;
}

void battery_test_stop(void) {
    TaskHandle_t t = s_task;
    if (!t) return;
    s_stop = true;
    xTaskNotifyGive(t);
}

void battery_test_resume(void) {
    s_st.number = (int)nv_get("num");
    if (nv_get("bt_restore")) {
        nv_set("bt_restore", 0);
        phone_link_bt_set(true);
    }
    if (nv_get("running") && !s_task) spawn(true);
}

void battery_test_get(battery_test_status_t *out) { *out = s_st; }
