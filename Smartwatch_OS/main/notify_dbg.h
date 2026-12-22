// File: Smartwatch_OS/main/notify_dbg.h
//
// Notification debug log on the SD card: /sdcard/notify_log.txt (rotates to notify_log_old.txt at 512 KB).
//
// Records everything between "iPhone connects" and "banner shown": BLE connect / disconnect (with reason codes),
// pairing / encryption, connection parameter changes (battery saver), ANCS discovery steps and ATT status codes,
// every raw Notification Source / Data Source packet, filtering (muted app, silent, queue full), time-outs,
// screen wake + banner, plus a heartbeat every 30 s (BLE / ANCS state, low-power mode, heap, SD).
//
// Lines are queued in PSRAM and written by one low-priority task, so calling ndbg() from the NimBLE host task is
// safe and quick. The file is opened, appended and closed for every batch (SD hand-over to USB stays safe).
// Set NOTIFY_DBG_ENABLED to 0 to compile it all out.
#ifndef NOTIFY_DBG_H
#define NOTIFY_DBG_H

#include <stdint.h>
#include <stddef.h>

#ifndef NOTIFY_DBG_ENABLED
#define NOTIFY_DBG_ENABLED 0
#endif

#if NOTIFY_DBG_ENABLED
void notify_dbg_init(void);                                    // once from app_main(), after sd_card_mount()
void ndbg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void ndbg_hex(const char *label, const uint8_t *d, size_t n);  // "label (n bytes): 01 02 ..." (first 24 bytes)
#else
#define notify_dbg_init()   ((void)0)
#define ndbg(...)           ((void)0)
#define ndbg_hex(l, d, n)   ((void)0)
#endif

#endif // NOTIFY_DBG_H
