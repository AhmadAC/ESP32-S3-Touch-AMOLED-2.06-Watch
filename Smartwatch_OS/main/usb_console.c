// File: Smartwatch_OS/main/usb_console.c
//
// See usb_console.h. Overview:
//   * usb_console_poll() runs inside button_task. Once per second it looks at the PMU: USB power present -> the
//     USB Serial/JTAG RX FIFO is read every call (it holds one 64-byte USB packet, a command line is much shorter).
//   * Characters are collected into a line, the line is run, the answer goes out through stdout, i.e. the same
//     console channel as the log lines (so it never interleaves in the middle of a log line).
//   * "settime" re-uses wifi_app_set_time() (the same function the phone app and the Wi-Fi setup page call), so the
//     time zone is saved in NVS and the PCF85063 RTC is written as well.
#include "usb_console.h"
#include "battery.h"
#include "wifi_app.h"
#include "rtc_clock.h"
#include "hardware_button.h"
#include "display_brightness.h"
#include "task_util.h"
#include "bsp/esp-bsp.h"
#include "lvgl.h"
#include "hal/usb_serial_jtag_ll.h"
#include "soc/rtc_cntl_reg.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/time.h>
#include <time.h>

static const char *TAG = "USB_CONSOLE";

#define LINE_MAX_LEN      96
#define VBUS_CHECK_MS     1000
#define EPOCH_MIN         1735689600LL    // 2025-01-01: anything older is certainly a wrong clock
#define EPOCH_MAX         4102444800LL    // 2100-01-01
#define BOOTLOADER_MAGIC_DELAY_MS 700     // how long "Flash mode" stays on screen before the restart

static char     s_line[LINE_MAX_LEN];
static uint8_t  s_len = 0;
static bool     s_overflow = false;
static bool     s_echo = true;
static bool     s_vbus = false;
static bool     s_checked = false;
static uint32_t s_last_check_ms = 0;

// ---------------------------------------------------------------------------------------------------------------
// Output (stdout = console channel shared with ESP_LOG)
// ---------------------------------------------------------------------------------------------------------------
static void out_raw(const char *s) { fputs(s, stdout); fflush(stdout); }

static void reply(const char *fmt, ...) {
    char buf[200];
    int n = snprintf(buf, sizeof buf, "@watch ");
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf + n, sizeof buf - n - 3, fmt, ap);
    va_end(ap);
    strcat(buf, "\r\n");
    out_raw(buf);
}

// ---------------------------------------------------------------------------------------------------------------
// Bootloader ("Flash")
// ---------------------------------------------------------------------------------------------------------------
static void enter_download_mode_now(void) {
    ESP_LOGW(TAG, "restarting into the ROM serial bootloader");
    // The ROM looks at this bit on the next boot and goes into download mode, as if BOOT had been held during reset.
    // The USB Serial/JTAG peripheral is the one in use (never switched to TinyUSB in the normal firmware), so the
    // watch re-appears on the computer as the same ESP32-S3 USB serial device, now speaking the esptool protocol.
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    esp_restart();
    for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); }
}

static void show_flash_screen(void) {
    if (!bsp_display_lock(1000)) return;
    lv_obj_t *root = lv_obj_create(lv_layer_sys());
    lv_obj_remove_style_all(root);
    lv_obj_set_size(root, BSP_LCD_H_RES, BSP_LCD_V_RES);
    lv_obj_set_style_bg_color(root, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(root, LV_OPA_COVER, 0);
    lv_obj_remove_flag(root, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(root, LV_OBJ_FLAG_CLICKABLE);      // swallow touches while the screen is up

    lv_obj_t *ic = lv_label_create(root);
    lv_label_set_text(ic, LV_SYMBOL_DOWNLOAD);
    lv_obj_set_style_text_font(ic, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(ic, lv_color_make(255, 170, 0), 0);
    lv_obj_align(ic, LV_ALIGN_TOP_MID, 0, 100);

    lv_obj_t *t = lv_label_create(root);
    lv_label_set_text(t, "Flash mode");
    lv_obj_set_style_text_font(t, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(t, lv_color_white(), 0);
    lv_obj_align(t, LV_ALIGN_TOP_MID, 0, 160);

    lv_obj_t *s = lv_label_create(root);
    lv_label_set_long_mode(s, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(s, 340);
    lv_obj_set_style_text_align(s, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(s, "Bootloader is starting.\nFlash the watch from your computer.");
    lv_obj_set_style_text_font(s, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s, lv_color_make(200, 200, 205), 0);
    lv_obj_align(s, LV_ALIGN_TOP_MID, 0, 225);

    lv_obj_t *h = lv_label_create(root);
    lv_label_set_long_mode(h, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(h, 340);
    lv_obj_set_style_text_align(h, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(h, "To leave without flashing: hold PWR for 5 s, then switch the watch on again.");
    lv_obj_set_style_text_font(h, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(h, lv_color_make(140, 140, 150), 0);
    lv_obj_align(h, LV_ALIGN_TOP_MID, 0, 380);

    lv_display_trigger_activity(lv_display_get_default());
    bsp_display_unlock();
}

static void bootloader_task(void *arg) {
    (void)arg;
    if (!is_screen_on) screen_set_on(true);          // REPL command with the display off: wake it so the message shows
    show_flash_screen();
    vTaskDelay(pdMS_TO_TICKS(BOOTLOADER_MAGIC_DELAY_MS));
    brightness_preview(15);                          // the panel keeps its last picture in download mode: dim it (AMOLED)
    vTaskDelay(pdMS_TO_TICKS(150));
    enter_download_mode_now();
    vTaskDelete(NULL);
}

static volatile bool s_bl_busy = false;

void usb_console_request_bootloader(void) {
    if (s_bl_busy) return;                           // double tap
    s_bl_busy = true;
    ESP_LOGW(TAG, "Flash requested");
    if (task_create_retry(bootloader_task, "to_bootloader", 4096, NULL, 4, NULL, 4) != pdPASS) {
        // No RAM for a task: skip the message and restart right here.
        enter_download_mode_now();
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------------------------------------------
static int utc_offset_east_min(time_t now) {
    struct tm g;
    gmtime_r(&now, &g);
    g.tm_isdst = -1;
    time_t as_local = mktime(&g);                    // the UTC wall clock read as local time
    return (int)((now - as_local) / 60);             // local = UTC + offset
}

static void describe_time(const char *tag) {
    time_t now = time(NULL);
    struct tm lt;
    localtime_r(&now, &lt);
    char ts[32];
    strftime(ts, sizeof ts, "%Y-%m-%d %H:%M:%S", &lt);
    const char *tz = getenv("TZ");
    reply("OK %s epoch=%lld local=%s utc_offset_min=%d tz=%s", tag, (long long)now, ts, utc_offset_east_min(now),
          tz ? tz : "");
}

static bool parse_ll(const char *s, long long *out) {
    if (!s || !*s) return false;
    char *end = NULL;
    long long v = strtoll(s, &end, 10);
    if (*end != '\0') return false;
    *out = v;
    return true;
}

static void cmd_settime(char *a1, char *a2) {
    long long epoch = 0, off = 0;
    if (!parse_ll(a1, &epoch)) { reply("ERR settime usage: settime <epoch_seconds> [<utc_offset_minutes_east>]"); return; }
    if (epoch < EPOCH_MIN || epoch > EPOCH_MAX) { reply("ERR settime epoch out of range"); return; }
    if (a2) {
        if (!parse_ll(a2, &off) || off < -14 * 60 || off > 14 * 60) { reply("ERR settime offset must be -840..840 minutes"); return; }
        // wifi_app_set_time() takes the JavaScript convention (minutes WEST of UTC), i.e. the opposite sign.
        if (!wifi_app_set_time((long)epoch, (long)(-off))) { reply("ERR settime rejected"); return; }
    } else {
        struct timeval tv = { .tv_sec = (time_t)epoch, .tv_usec = 0 };
        settimeofday(&tv, NULL);
        sync_external_rtc_time();
    }
    ESP_LOGI(TAG, "time set over USB: %lld (offset %s)", epoch, a2 ? a2 : "unchanged");
    describe_time("settime");
}

static void cmd_help(void) {
    reply("OK help: ping | time | settime <epoch> [<utc_offset_min_east>] | echo on|off | bootloader | reboot");
}

static void run_command(char *line) {
    char *save = NULL;
    char *cmd = strtok_r(line, " \t", &save);
    if (!cmd) return;
    char *a1 = strtok_r(NULL, " \t", &save);
    char *a2 = strtok_r(NULL, " \t", &save);

    if (!strcasecmp(cmd, "ping"))                                  reply("OK ping pong");
    else if (!strcasecmp(cmd, "time"))                             describe_time("time");
    else if (!strcasecmp(cmd, "settime"))                          cmd_settime(a1, a2);
    else if (!strcasecmp(cmd, "echo")) {
        if (a1 && !strcasecmp(a1, "off"))      { s_echo = false; reply("OK echo off"); }
        else if (a1 && !strcasecmp(a1, "on"))  { s_echo = true;  reply("OK echo on"); }
        else                                   reply("ERR echo on|off");
    }
    else if (!strcasecmp(cmd, "bootloader") || !strcasecmp(cmd, "flash") || !strcasecmp(cmd, "download")) {
        reply("OK bootloader restarting into download mode");
        usb_console_request_bootloader();
    }
    else if (!strcasecmp(cmd, "reboot") || !strcasecmp(cmd, "reset")) {
        reply("OK reboot");
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_restart();
    }
    else if (!strcasecmp(cmd, "help") || !strcmp(cmd, "?"))        cmd_help();
    else                                                           reply("ERR unknown command '%s' (try help)", cmd);
}

// ---------------------------------------------------------------------------------------------------------------
// Line editor
// ---------------------------------------------------------------------------------------------------------------
static void feed(char c) {
    if (c == '\r' || c == '\n') {
        if (s_len == 0 && !s_overflow) return;       // empty line, or the \n of a \r\n pair
        if (s_echo) out_raw("\r\n");
        if (s_overflow) {
            reply("ERR line too long");
        } else {
            s_line[s_len] = '\0';
            run_command(s_line);
        }
        s_len = 0;
        s_overflow = false;
        return;
    }
    if (c == 0x08 || c == 0x7f) {                    // backspace / delete
        if (s_len > 0) { s_len--; if (s_echo) out_raw("\b \b"); }
        return;
    }
    if (c < 0x20 || c > 0x7e) return;                // ignore control characters and anything non-ASCII
    if (s_len < LINE_MAX_LEN - 1) {
        s_line[s_len++] = c;
        if (s_echo) { char e[2] = { c, 0 }; out_raw(e); }
    } else {
        s_overflow = true;
    }
}

void usb_console_poll(uint32_t now_ms) {
    if (!s_checked || (uint32_t)(now_ms - s_last_check_ms) >= VBUS_CHECK_MS) {
        s_checked = true;
        s_last_check_ms = now_ms;
        bool v = axp2101_is_vbus_good();
        if (v != s_vbus) {
            s_vbus = v;
            s_len = 0; s_overflow = false; s_echo = true;      // fresh line editor for every plug-in
            ESP_LOGI(TAG, "USB power %s: serial REPL %s", v ? "attached" : "removed", v ? "listening" : "off");
        }
    }
    if (!s_vbus) return;

    // The RX FIFO holds at most one 64-byte USB packet. Drain it completely every call.
    uint8_t buf[64];
    int guard = 4;
    while (guard-- > 0 && usb_serial_jtag_ll_rxfifo_data_available()) {
        uint32_t n = usb_serial_jtag_ll_read_rxfifo(buf, sizeof buf);
        if (n == 0) break;
        for (uint32_t i = 0; i < n; i++) feed((char)buf[i]);
    }
}
