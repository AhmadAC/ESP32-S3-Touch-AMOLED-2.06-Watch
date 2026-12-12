// File: Smartwatch_OS/main/task_util.c
//
// Permanent media workers with their stacks in PSRAM. See task_util.h.
#include "task_util.h"
#include <stdbool.h>

#define MEDIA_WORKERS      5        // audio + video/picture + recorder + beeper/alarm, with one spare
#define MEDIA_STACK_BYTES  8192     // the largest stack any of the jobs used before (mp3)

static const char *TAG = "MEDIA_TASK";

typedef struct {
    StaticTask_t   tcb;             // internal RAM (static .bss), as FreeRTOS requires
    StackType_t   *stack;           // PSRAM
    TaskHandle_t   task;
    TaskFunction_t fn;
    void          *arg;
    bool           busy;
} worker_t;

static worker_t     s_w[MEDIA_WORKERS];
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static void worker_task(void *p) {
    worker_t *w = (worker_t *)p;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!w->fn) continue;
        w->fn(w->arg);
        ESP_LOGD(TAG, "job done, stack min free %u B", (unsigned)uxTaskGetStackHighWaterMark(NULL));
        portENTER_CRITICAL(&s_mux);
        w->fn = NULL;
        w->busy = false;
        portEXIT_CRITICAL(&s_mux);
    }
}

void media_task_init(void) {
    static const char *const NAMES[MEDIA_WORKERS] = { "media0", "media1", "media2", "media3", "media4" };
    for (int i = 0; i < MEDIA_WORKERS; i++) {
        worker_t *w = &s_w[i];
        if (w->task) continue;
        w->stack = (StackType_t *)heap_caps_aligned_alloc(16, MEDIA_STACK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!w->stack) { ESP_LOGE(TAG, "no PSRAM for worker %d", i); continue; }
        w->task = xTaskCreateStatic(worker_task, NAMES[i], MEDIA_STACK_BYTES, w, 1, w->stack, &w->tcb);
    }
}

BaseType_t media_task_run(TaskFunction_t fn, void *arg, UBaseType_t prio, TaskHandle_t *out) {
    worker_t *w = NULL;
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < MEDIA_WORKERS && !w; i++) {
        if (s_w[i].task && !s_w[i].busy) { w = &s_w[i]; w->busy = true; }
    }
    portEXIT_CRITICAL(&s_mux);
    if (!w) { ESP_LOGE(TAG, "all media workers are busy"); return pdFAIL; }
    w->arg = arg;
    w->fn = fn;
    if (out) *out = w->task;
    vTaskPrioritySet(w->task, prio);
    xTaskNotifyGive(w->task);
    return pdPASS;
}
