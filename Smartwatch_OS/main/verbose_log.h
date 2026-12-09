// File: Smartwatch_OS/main/verbose_log.h
//
// Verbose serial ("REPL") output for the flasher's terminal tab.
//
// The flasher only reads the UART console at 115200 baud, so everything it shows comes from
// ESP_LOGx(). This module makes the firmware talk a lot more:
//   * boot banner + reset reason, repeated shortly after boot (the terminal usually connects
//     after the boot messages have already gone by)
//   * a status block every VLOG_STATUS_PERIOD_MS: uptime, heaps, every task with its minimum
//     free stack
//   * vlog_trace(): a log line that is ALSO stored as a "breadcrumb" in RTC memory. RTC memory
//     survives a panic reboot, so after a crash the next boot prints the last breadcrumbs.
//     That shows which step was running when the watch crashed, without needing the .elf file
//     to decode the backtrace.
//
// Set VERBOSE_LOG_ENABLED to 0 (compile flag or here) to compile all of it out.
#ifndef VERBOSE_LOG_H
#define VERBOSE_LOG_H

#include <stdint.h>
#include "esp_log.h"

#ifndef VERBOSE_LOG_ENABLED
#define VERBOSE_LOG_ENABLED 1
#endif

#define VLOG_STATUS_PERIOD_MS  15000

#if VERBOSE_LOG_ENABLED

// Call first thing in app_main(). Prints the banner, the breadcrumbs of a previous crash and
// starts the low-priority status task.
void verbose_log_init(void);

// Log line (INFO level) that is also kept as a crash breadcrumb. Keep these low-frequency.
void vlog_trace(const char *tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

// One-line heap snapshot: internal free / largest / DMA largest / PSRAM free / lowest-ever free.
void vlog_heap(const char *tag, const char *where);

#else

#define verbose_log_init()        ((void)0)
#define vlog_trace(...)           ((void)0)
#define vlog_heap(tag, where)     ((void)0)

#endif

#endif // VERBOSE_LOG_H
