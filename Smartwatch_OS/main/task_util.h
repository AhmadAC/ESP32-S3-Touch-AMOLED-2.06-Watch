// File: Smartwatch_OS/main/task_util.h
//
// Starting a playback / decoder task needs one block of INTERNAL RAM for its stack (4-8 KB). On the running watch
// (Wi-Fi + BLE + LVGL + SD + audio) the internal heap is nearly full and fragmented, so xTaskCreate() can fail
// even though the same call worked a few firmware versions ago: pictures, .bin / mjpeg videos, wav and mp3 all
// ended with "Out of memory" for exactly this reason.
//
// task_create_retry() tries again a few times with a short pause. Other tasks free their short-lived internal
// buffers all the time (SD reads, LVGL draw jobs, Wi-Fi), so the second or third try usually finds a block.
// Returns pdPASS on success. Safe to call with the LVGL lock held (the pauses are at most attempts * 25 ms).
#ifndef TASK_UTIL_H
#define TASK_UTIL_H

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"

static inline BaseType_t task_create_retry(TaskFunction_t fn, const char *name, uint32_t stack_bytes, void *arg,
                                           UBaseType_t prio, TaskHandle_t *out, int attempts)
{
    if (attempts < 1) attempts = 1;
    for (int i = 0; i < attempts; i++) {
        if (xTaskCreate(fn, name, stack_bytes, arg, prio, out) == pdPASS) {
            if (i > 0) ESP_LOGW("TASK", "task '%s' started on try %d", name, i + 1);
            return pdPASS;
        }
        ESP_LOGW("TASK", "task '%s' (stack %u B): no internal RAM (free %u, largest block %u), try %d/%d",
                 name, (unsigned)stack_bytes,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT), i + 1, attempts);
        if (i + 1 < attempts) vTaskDelay(pdMS_TO_TICKS(25));
    }
    return pdFAIL;
}

// ---------------------------------------------------------------------------------------------------------------
// Media workers (task_util.c): MP3, WAV, video, picture, recorder, beeper and alarm jobs.
//
// Retrying is not enough while Bluetooth is on: the internal RAM then has NO free block big enough for a task stack.
// These workers are created once at boot and never deleted. Their stacks are in PSRAM, so starting a job needs no
// memory at all.
//
// RULES for a job function:
//   * end with `return`, never vTaskDelete()
//   * no flash access (NVS read/write, esp_partition, esp_restart): the flash cache is switched off during those
//     and a PSRAM stack cannot be used then. Read settings in the caller, before starting the job.
// ---------------------------------------------------------------------------------------------------------------
void media_task_init(void);

// Runs fn(arg) on a free worker at priority `prio`. *out (optional) is set before fn starts.
// Returns pdFAIL only if every worker is busy (or media_task_init() failed).
BaseType_t media_task_run(TaskFunction_t fn, void *arg, UBaseType_t prio, TaskHandle_t *out);

#endif // TASK_UTIL_H
