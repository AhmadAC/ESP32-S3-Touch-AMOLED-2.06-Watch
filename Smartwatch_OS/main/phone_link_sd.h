// File: Smartwatch_OS/main/phone_link_sd.h
#ifndef PHONE_LINK_SD_H
#define PHONE_LINK_SD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*pl_ble_send_fn)(const uint8_t *data, size_t len);

void pl_url_decode(char *dst, const char *src, size_t max);
bool pl_sd_valid_path(const char *path);
bool pl_sd_is_watchface_path(const char *path);
bool pl_sd_rm_recursive(const char *path);
bool pl_sd_mkdir(const char *path);
bool pl_sd_mv(const char *from, const char *to);
bool pl_sd_clear_watchface(void);

// Chunked upload session (used by BLE; HTTP streams directly)
bool pl_sd_up_begin(const char *path, uint32_t expected_size, bool reload_wf);
bool pl_sd_up_write(uint32_t offset, const uint8_t *data, size_t len);
bool pl_sd_up_finish(void);
void pl_sd_up_abort(void);

// Async BLE workers (run off the NimBLE host task)
void pl_sd_ble_list_async(const char *path, uint32_t seq, pl_ble_send_fn send_fn);
void pl_sd_ble_get_async(const char *path, pl_ble_send_fn send_fn);
void pl_sd_ble_get_abort(void);
void pl_sd_ble_rm_async(const char *path, pl_ble_send_fn send_fn);

uint32_t pl_crc32_update(uint32_t crc, const uint8_t *buf, size_t len);

#endif // PHONE_LINK_SD_H