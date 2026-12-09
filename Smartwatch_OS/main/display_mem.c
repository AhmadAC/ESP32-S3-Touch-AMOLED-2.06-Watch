// File: Smartwatch_OS/main/display_mem.c
#include "display_mem.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char *TAG = "DISP_MEM";
static uint8_t *s_draw_buf1 = NULL;     // live for the whole run, never freed
static uint8_t *s_draw_buf2 = NULL;

#define DRAW_BUF_CAPS (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)

bool display_mem_install_draw_buffer(lv_display_t *disp) {
#if !DISPLAY_MEM_ENABLE
    (void)disp;
    ESP_LOGW(TAG, "DISPLAY_MEM_ENABLE=0: keeping the BSP draw buffers");
    return false;
#else
    if (disp == NULL) return false;
    if (s_draw_buf1 != NULL) return true;

    int32_t  hres = lv_display_get_horizontal_resolution(disp);
    int32_t  vres = lv_display_get_vertical_resolution(disp);
    int32_t  rows = DISPLAY_DRAW_ROWS < vres ? DISPLAY_DRAW_ROWS : vres;
    uint32_t bpp  = lv_color_format_get_size(lv_display_get_color_format(disp));
    size_t   size = (size_t)hres * (size_t)rows * (size_t)bpp;

    ESP_LOGI(TAG, "before: internal DMA largest block %u",
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));

    s_draw_buf1 = (uint8_t *)heap_caps_aligned_alloc(64, size, DRAW_BUF_CAPS);
    s_draw_buf2 = (uint8_t *)heap_caps_aligned_alloc(64, size, DRAW_BUF_CAPS);
    if (s_draw_buf1 == NULL || s_draw_buf2 == NULL) {
        // Never run with ONE buffer: LVGL would overwrite memory the DMA is still sending
        // (striped / torn picture). Keep the BSP's own (double) buffers instead.
        ESP_LOGE(TAG, "cannot allocate 2 x %u bytes of internal DMA RAM, keeping the BSP draw buffers",
                 (unsigned)size);
        heap_caps_free(s_draw_buf1);
        heap_caps_free(s_draw_buf2);
        s_draw_buf1 = s_draw_buf2 = NULL;
        return false;
    }

    lv_display_set_buffers(disp, s_draw_buf1, s_draw_buf2, (uint32_t)size, LV_DISPLAY_RENDER_MODE_PARTIAL);

    ESP_LOGI(TAG, "LVGL now renders %d x %d chunks, double buffered, 2 x %u bytes of internal DMA RAM @%p/%p",
             (int)hres, (int)rows, (unsigned)size, (void *)s_draw_buf1, (void *)s_draw_buf2);
    ESP_LOGI(TAG, "after: internal DMA largest block %u",
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    return true;
#endif
}
