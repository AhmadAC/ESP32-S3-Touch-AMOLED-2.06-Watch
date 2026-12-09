// File: Smartwatch_OS/main/camera_recv.c
//
// Camera video receiver for the watch. Three interchangeable transports feed
// the same JPEG reassembler / decoder:
//
//   * Wi-Fi raw   - 802.11 data frames sniffed in promiscuous mode
//                   (legacy "CAM" header, "robot" 0xCAFEBABE header, or "CV" v2)
//   * ESP-NOW     - "CV" v2 packets, plus the pyCAR/ROBOT discovery handshakes
//   * BLE         - "CV" v2 packets as GATT notifications (see camera_ble.c)
//
// All radio work happens in ONE worker task so the UI thread never blocks.
#include "camera_recv.h"
#include "jpeg_px.h"
#include "camera_reasm.h"
#include "camera_ble.h"
#include "wifi_app.h"
#include "sd_card.h"

#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

static const char *TAG = "CAMERA_RECV";

#define CAM_LEGACY_CHUNK  1300
#define CAM_ROBOT_CHUNK   1000
#define CAM_ROBOT_MAGIC   0xCAFEBABEu

#define CAM_DEBUG_DUMP    1
#define CAM_LINK_TIMEOUT_MS 3000
#define CAM_SD_DIR        SD_MOUNT_POINT "/ESPcam"
#define CAM_SCALE_MAX_SRC 640
#define CAM_JD_POOL_BYTES (16 * 1024)

uint8_t *canvas_buffer = NULL;
volatile bool new_frame_ready = false;
uint8_t *latest_frame_buffer = NULL;
uint32_t latest_frame_len = 0;

enum { XI_RAW = 0, XI_NOW = 1, XI_BLE = 2, XI_COUNT = 3 };

typedef struct {
    cam_reasm_t r;
    volatile uint32_t pkts;
    volatile uint32_t frames;
} xport_t;

static xport_t      s_x[XI_COUNT];
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t  *s_ready_buf = NULL;
static uint8_t  *s_decode_buf = NULL;
static uint8_t  *s_jd_pool = NULL;
static uint32_t  s_ready_len = 0;

static volatile uint32_t s_last_frame_ms = 0;
static volatile uint32_t s_frames_total = 0;
static volatile uint32_t s_raw_seen = 0;
static uint32_t s_decode_err = 0;
static volatile bool s_vflip = false;

static volatile bool     s_rec_active = false;
static volatile bool     s_rec_stop_req = false;
static volatile bool     s_rec_next_full = false;
static uint8_t          *s_rec_next_buf = NULL;
static uint8_t          *s_rec_write_buf = NULL;
static uint32_t          s_rec_next_len = 0;
static uint32_t          s_rec_frames = 0;
static SemaphoreHandle_t s_rec_copy_mtx = NULL;
static SemaphoreHandle_t s_rec_ctrl_mtx = NULL;
static TaskHandle_t      s_rec_task = NULL;

static TaskHandle_t     s_task = NULL;
static volatile bool    s_want_run = false;
static volatile uint8_t s_want_mask = CAM_XPORT_ALL;

static bool s_radio = false, s_raw_on = false, s_now_on = false, s_ble_on = false;

static uint8_t s_watch_mac[6];
static const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

#define HS_LEGACY_ACK 0x01
#define HS_ROBOT_REQ  0x02
static struct { uint8_t flags; uint8_t legacy_mac[6]; uint8_t robot_mac[6]; } s_hs;
static uint8_t  s_cam_mac[6];
static bool     s_cam_known = false;
static uint32_t s_hs_legacy_cnt = 0, s_hs_robot_cnt = 0;
static uint8_t  s_xp_sent = 0xFF;

typedef struct {
    char    message[16];
    uint8_t mac_addr[6];
} __attribute__((packed)) pairing_packet_t;

static inline uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static inline uint16_t rd16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }
static inline uint32_t rd32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }

bool is_camera_connected(void)
{
    uint32_t t = s_last_frame_ms;
    return s_want_run && t != 0 && (now_ms() - t) < CAM_LINK_TIMEOUT_MS;
}

static bool ensure_cam_dir(void)
{
    if (!sd_card_is_mounted() && !sd_card_mount()) {
        ESP_LOGE(TAG, "SD card not available");
        return false;
    }
    struct stat st;
    if (stat(CAM_SD_DIR, &st) == 0) {
        if (S_ISDIR(st.st_mode)) return true;
        ESP_LOGE(TAG, "%s exists and is not a directory", CAM_SD_DIR);
        return false;
    }
    if (mkdir(CAM_SD_DIR, 0775) == 0 || errno == EEXIST) {
        ESP_LOGI(TAG, "Created folder %s", CAM_SD_DIR);
        return true;
    }
    ESP_LOGE(TAG, "mkdir %s failed (errno=%d)", CAM_SD_DIR, errno);
    return false;
}

static void make_media_path(const char *prefix, const char *ext, char *out, size_t n)
{
    time_t now = time(NULL);
    struct tm tmv;
    localtime_r(&now, &tmv);
    struct stat st;
    for (int i = 0; i < 100; i++) {
        if (i == 0) {
            snprintf(out, n, "%s/%s_%04d%02d%02d_%02d%02d%02d.%s",
                     CAM_SD_DIR, prefix, tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                     tmv.tm_hour, tmv.tm_min, tmv.tm_sec, ext);
        } else {
            snprintf(out, n, "%s/%s_%04d%02d%02d_%02d%02d%02d_%d.%s",
                     CAM_SD_DIR, prefix, tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                     tmv.tm_hour, tmv.tm_min, tmv.tm_sec, i, ext);
        }
        if (stat(out, &st) != 0) return;
    }
}

unsigned int jpg_input_func(JDEC *jd, uint8_t *buf, unsigned int num)
{
    jpeg_decode_t *dec = (jpeg_decode_t *)jd->device;
    if (dec->offset + num > dec->len) num = dec->len - dec->offset;
    if (buf) memcpy(buf, dec->data + dec->offset, num);
    dec->offset += num;
    return num;
}

unsigned int jpg_output_func(JDEC *jd, void *bitmap, JRECT *rect)
{
    jpeg_decode_t *dec = (jpeg_decode_t *)jd->device;
    int w = rect->right - rect->left + 1;
    int h = rect->bottom - rect->top + 1;
    for (int y = 0; y < h; y++) {
        uint32_t oy = dec->y_off + rect->top + y;
        if (oy >= dec->out_height) break;
        for (int x = 0; x < w; x++) {
            uint32_t ox = dec->x_off + rect->left + x;
            if (ox >= dec->out_width) break;
            uint16_t px = jpx_get(bitmap, y * w + x);
#if CAM_SWAP_BYTES
            px = (uint16_t)((px << 8) | (px >> 8));
#endif
            dec->out_buf[oy * dec->out_width + ox] = px;
        }
    }
    return 1;
}

typedef struct {
    jpeg_decode_t base;
    uint16_t src_w;
    uint16_t src_h;
    bool     vflip;
} stream_decode_t;

static uint16_t *s_map_x0 = NULL;
static uint16_t *s_map_x1 = NULL;
static uint16_t *s_map_y0 = NULL;
static uint16_t *s_map_y1 = NULL;
static uint16_t  s_map_w = 0, s_map_h = 0;

static void ensure_scale_maps(uint16_t sw, uint16_t sh)
{
    if (!s_map_x0 || sw == 0 || sh == 0 || sw > CAM_SCALE_MAX_SRC || sh > CAM_SCALE_MAX_SRC) return;
    if (s_map_w == sw && s_map_h == sh) return;
    for (uint16_t x = 0; x < sw; x++) {
        s_map_x0[x] = (uint16_t)(((uint32_t)x * CAM_DISP_WIDTH) / sw);
        s_map_x1[x] = (uint16_t)(((uint32_t)(x + 1) * CAM_DISP_WIDTH) / sw);
    }
    for (uint16_t y = 0; y < sh; y++) {
        s_map_y0[y] = (uint16_t)(((uint32_t)y * CAM_DISP_HEIGHT) / sh);
        s_map_y1[y] = (uint16_t)(((uint32_t)(y + 1) * CAM_DISP_HEIGHT) / sh);
    }
    s_map_w = sw;
    s_map_h = sh;
}

static unsigned int stream_output_func(JDEC *jd, void *bitmap, JRECT *rect)
{
    stream_decode_t *dec = (stream_decode_t *)jd->device;
    int bw = rect->right - rect->left + 1;
    int bh = rect->bottom - rect->top + 1;
    uint16_t sw = dec->src_w;
    uint16_t sh = dec->src_h;
    uint16_t *out = dec->base.out_buf;

    if (!s_map_x0 || sw == 0 || sh == 0 || sw > CAM_SCALE_MAX_SRC || sh > CAM_SCALE_MAX_SRC) return 1;

    int sx_end = rect->right + 1;
    if (sx_end > (int)sw) sx_end = (int)sw;
    int block_dx0 = (rect->left < sw) ? s_map_x0[rect->left] : CAM_DISP_WIDTH;
    int block_dx1 = (sx_end > 0) ? s_map_x1[sx_end - 1] : 0;
    int block_dw = block_dx1 - block_dx0;
    if (block_dw <= 0) return 1;

    for (int y = 0; y < bh; y++) {
        uint16_t sy = (uint16_t)(rect->top + y);
        if (sy >= sh) break;
        uint16_t fsy = dec->vflip ? (uint16_t)(sh - 1 - sy) : sy;
        uint16_t dy0 = s_map_y0[fsy];
        uint16_t dy1 = s_map_y1[fsy];
        if (dy0 >= dy1 || dy1 > CAM_DISP_HEIGHT) continue;

        uint16_t *row0 = out + (size_t)dy0 * CAM_DISP_WIDTH;
        for (int x = 0; x < bw; x++) {
            uint16_t sx = (uint16_t)(rect->left + x);
            if (sx >= sw) break;
            uint16_t px = jpx_get(bitmap, y * bw + x);
#if CAM_SWAP_BYTES
            px = (uint16_t)((px << 8) | (px >> 8));
#endif
            uint16_t dx0 = s_map_x0[sx];
            uint16_t dx1 = s_map_x1[sx];
            for (uint16_t dx = dx0; dx < dx1; dx++) row0[dx] = px;
        }
        for (uint16_t dy = dy0 + 1; dy < dy1; dy++) {
            memcpy(out + (size_t)dy * CAM_DISP_WIDTH + block_dx0,
                   row0 + block_dx0,
                   (size_t)block_dw * sizeof(uint16_t));
        }
    }
    return 1;
}

static void describe_jpeg(const uint8_t *d, uint32_t len, char *out, size_t cap)
{
    size_t n = 0;
    out[0] = '\0';
    n += snprintf(out + n, cap - n, "%s", (len >= 2 && d[0] == 0xFF && d[1] == 0xD8) ? "SOI" : "NO-SOI");
    uint32_t pos = 2;
    for (int shown = 0; shown < 12 && pos + 4 <= len && n + 40 < cap; ) {
        if (d[pos] != 0xFF) { n += snprintf(out + n, cap - n, " BAD-MARKER@%u(0x%02X)", (unsigned)pos, d[pos]); break; }
        uint8_t m = d[pos + 1];
        if (m == 0xFF) { pos++; continue; }
        uint32_t seg = ((uint32_t)d[pos + 2] << 8) | d[pos + 3];
        n += snprintf(out + n, cap - n, " %02X@%u(len %u)", m, (unsigned)pos, (unsigned)seg);
        if ((m == 0xC0 || m == 0xC1 || m == 0xC2) && pos + 12 <= len) {
            n += snprintf(out + n, cap - n, "[%s %ux%u comps=%u samp=%02X]",
                          m == 0xC2 ? "PROGRESSIVE" : "baseline",
                          (unsigned)(((uint32_t)d[pos + 7] << 8) | d[pos + 8]),
                          (unsigned)(((uint32_t)d[pos + 5] << 8) | d[pos + 6]),
                          d[pos + 9], d[pos + 11]);
        }
        if (m == 0xDA) break;
        pos += 2 + seg;
        shown++;
    }
    bool eoi = len >= 2 && d[len - 2] == 0xFF && d[len - 1] == 0xD9;
    snprintf(out + n, cap - n, " | %s", eoi ? "ends with EOI" : "NO EOI at end");
}

static void report_bad_jpeg(const uint8_t *d, uint32_t len, int rc, uint32_t consumed)
{
    static uint32_t last_log = 0;
    static bool saved = false;
    uint32_t t = now_ms();

    if (!saved && sd_card_is_mounted()) {
        FILE *f = fopen(SD_MOUNT_POINT "/badcam.jpg", "wb");
        if (f) { fwrite(d, 1, len, f); fclose(f); saved = true; ESP_LOGW(TAG, "saved first bad frame to /sdcard/badcam.jpg"); }
    }
    if (t - last_log < 5000) return;
    last_log = t;

    char layout[320];
    describe_jpeg(d, len, layout, sizeof(layout));
    ESP_LOGW(TAG, "jd_prepare failed rc=%d: decoder read %u of %u bytes (%u bad frames so far)",
             rc, (unsigned)consumed, (unsigned)len, (unsigned)s_decode_err);
    ESP_LOGW(TAG, "frame layout: %s", layout);
    ESP_LOG_BUFFER_HEX_LEVEL(TAG, d, len < 32 ? len : 32, ESP_LOG_WARN);
}

bool camera_render_frame(void)
{
    if (!new_frame_ready || !canvas_buffer || !s_decode_buf || !s_jd_pool || !s_map_x0) return false;

    uint32_t len;
    portENTER_CRITICAL(&s_mux);
    if (!new_frame_ready) { portEXIT_CRITICAL(&s_mux); return false; }
    uint8_t *t = s_decode_buf; s_decode_buf = s_ready_buf; s_ready_buf = t;
    len = s_ready_len;
    new_frame_ready = false;
    portEXIT_CRITICAL(&s_mux);

    latest_frame_buffer = s_decode_buf;
    latest_frame_len = len;

    JDEC jd;
    stream_decode_t dec = {
        .base = {
            .data = s_decode_buf, .len = len, .offset = 0,
            .out_buf = (uint16_t *)canvas_buffer,
            .out_width = CAM_DISP_WIDTH, .out_height = CAM_DISP_HEIGHT,
        },
        .src_w = 0, .src_h = 0, .vflip = s_vflip,
    };

    for (int attempt = 0; attempt < 2; attempt++) {
        dec.base.offset = 0;
        JRESULT rc = jd_prepare(&jd, jpg_input_func, s_jd_pool, CAM_JD_POOL_BYTES, &dec);
        if (rc != JDR_OK) { s_decode_err++; report_bad_jpeg(s_decode_buf, len, (int)rc, dec.base.offset); return false; }

        uint8_t scale = 0;
        if (attempt == 0) {
            while (scale < 3 && (jd.width >> scale) > CAM_SCALE_MAX_SRC) scale++;
            while (scale < 3 && (jd.height >> scale) > CAM_SCALE_MAX_SRC) scale++;
            while (scale < 3 && ((jd.width >> (scale + 1)) >= 320 && (jd.height >> (scale + 1)) >= 240)) scale++;
        } else {
            while (scale < 3 && ((jd.width >> scale) > CAM_SCALE_MAX_SRC || (jd.height >> scale) > CAM_SCALE_MAX_SRC)) scale++;
        }

        uint16_t sw = (uint16_t)((jd.width + (1u << scale) - 1u) >> scale);
        uint16_t sh = (uint16_t)((jd.height + (1u << scale) - 1u) >> scale);
        if (sw == 0 || sh == 0 || sw > CAM_SCALE_MAX_SRC || sh > CAM_SCALE_MAX_SRC) {
            s_decode_err++;
            return false;
        }
        dec.src_w = sw;
        dec.src_h = sh;
        dec.vflip = s_vflip;
        ensure_scale_maps(sw, sh);

        rc = jd_decomp(&jd, stream_output_func, scale);
        if (rc == JDR_OK) return true;
        if (rc == JDR_PAR && scale > 0) continue;
        s_decode_err++;
        ESP_LOGW(TAG, "jd_decomp failed (%d)", (int)rc);
        return false;
    }
    return false;
}

void camera_toggle_vflip(void)
{
    s_vflip = !s_vflip;
    ESP_LOGI(TAG, "vertical flip %s", s_vflip ? "ON" : "OFF");
    if (canvas_buffer) {
        uint16_t *pix = (uint16_t *)canvas_buffer;
        for (int y = 0; y < CAM_DISP_HEIGHT / 2; y++) {
            uint16_t *top = pix + (size_t)y * CAM_DISP_WIDTH;
            uint16_t *bot = pix + (size_t)(CAM_DISP_HEIGHT - 1 - y) * CAM_DISP_WIDTH;
            for (int x = 0; x < CAM_DISP_WIDTH; x++) {
                uint16_t tmp = top[x];
                top[x] = bot[x];
                bot[x] = tmp;
            }
        }
    }
}

bool camera_get_vflip(void)
{
    return s_vflip;
}

void save_photo_to_sd(void)
{
    if (latest_frame_buffer == NULL || latest_frame_len == 0) {
        ESP_LOGE(TAG, "No frame to save");
        return;
    }
    if (!ensure_cam_dir()) return;

    char filepath[96];
    make_media_path("IMG", "jpg", filepath, sizeof(filepath));
    FILE *f = fopen(filepath, "wb");
    if (f == NULL) {
        ESP_LOGE(TAG, "Failed to open file for writing: %s", filepath);
        return;
    }
    size_t written = fwrite(latest_frame_buffer, 1, latest_frame_len, f);
    fclose(f);
    if (written == latest_frame_len) {
        ESP_LOGI(TAG, "Saved photo to: %s (%u bytes)", filepath, (unsigned)written);
    } else {
        ESP_LOGE(TAG, "Incomplete photo write: %s (%u/%u bytes)", filepath, (unsigned)written, (unsigned)latest_frame_len);
    }
}

static void rec_task(void *arg)
{
    FILE *f = (FILE *)arg;
    bool write_err = false;
    setvbuf(f, NULL, _IOFBF, 16384);

    while (!s_rec_stop_req && !write_err) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        while (s_rec_next_full && !s_rec_stop_req) {
            uint32_t wlen = 0;
            if (xSemaphoreTake(s_rec_copy_mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                if (s_rec_next_full) {
                    uint8_t *tmp = s_rec_write_buf;
                    s_rec_write_buf = s_rec_next_buf;
                    s_rec_next_buf = tmp;
                    wlen = s_rec_next_len;
                    s_rec_next_full = false;
                }
                xSemaphoreGive(s_rec_copy_mtx);
            }
            if (wlen > 0) {
                if (fwrite(s_rec_write_buf, 1, wlen, f) != wlen) {
                    ESP_LOGE(TAG, "MJPEG write error");
                    write_err = true;
                    break;
                }
                s_rec_frames++;
                if ((s_rec_frames % 15) == 0) fflush(f);
            }
        }
    }

    if (!write_err && s_rec_next_full && xSemaphoreTake(s_rec_copy_mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
        uint32_t wlen = s_rec_next_full ? s_rec_next_len : 0;
        if (wlen > 0) {
            uint8_t *tmp = s_rec_write_buf;
            s_rec_write_buf = s_rec_next_buf;
            s_rec_next_buf = tmp;
            s_rec_next_full = false;
            xSemaphoreGive(s_rec_copy_mtx);
            if (fwrite(s_rec_write_buf, 1, wlen, f) == wlen) s_rec_frames++;
        } else {
            xSemaphoreGive(s_rec_copy_mtx);
        }
    }

    fflush(f);
    fclose(f);
    s_rec_active = false;
    ESP_LOGI(TAG, "MJPEG recording stopped (%u frames saved)", (unsigned)s_rec_frames);
    s_rec_task = NULL;
    vTaskDelete(NULL);
}

static void rec_ensure_mutexes(void)
{
    if (!s_rec_copy_mtx) s_rec_copy_mtx = xSemaphoreCreateMutex();
    if (!s_rec_ctrl_mtx) s_rec_ctrl_mtx = xSemaphoreCreateMutex();
}

bool camera_start_recording(void)
{
    rec_ensure_mutexes();
    if (!s_rec_copy_mtx || !s_rec_ctrl_mtx) return false;
    xSemaphoreTake(s_rec_ctrl_mtx, portMAX_DELAY);

    if (s_rec_active || s_rec_task != NULL) {
        xSemaphoreGive(s_rec_ctrl_mtx);
        return true;
    }
    if (!ensure_cam_dir()) {
        xSemaphoreGive(s_rec_ctrl_mtx);
        return false;
    }

    if (!s_rec_next_buf)  s_rec_next_buf  = heap_caps_malloc(CAM_MAX_JPEG_BYTES, MALLOC_CAP_SPIRAM);
    if (!s_rec_write_buf) s_rec_write_buf = heap_caps_malloc(CAM_MAX_JPEG_BYTES, MALLOC_CAP_SPIRAM);
    if (!s_rec_next_buf || !s_rec_write_buf) {
        ESP_LOGE(TAG, "PSRAM alloc failed for MJPEG recording");
        free(s_rec_next_buf);  s_rec_next_buf = NULL;
        free(s_rec_write_buf); s_rec_write_buf = NULL;
        xSemaphoreGive(s_rec_ctrl_mtx);
        return false;
    }

    char filepath[96];
    make_media_path("VID", "mjpeg", filepath, sizeof(filepath));
    FILE *f = fopen(filepath, "wb");
    if (!f) {
        ESP_LOGE(TAG, "Failed to open %s for recording", filepath);
        free(s_rec_next_buf);  s_rec_next_buf = NULL;
        free(s_rec_write_buf); s_rec_write_buf = NULL;
        xSemaphoreGive(s_rec_ctrl_mtx);
        return false;
    }

    s_rec_next_full = false;
    s_rec_next_len = 0;
    s_rec_stop_req = false;
    s_rec_frames = 0;
    s_rec_active = true;

    if (xTaskCreate(rec_task, "cam_rec", 4096, f, 4, &s_rec_task) != pdPASS) {
        s_rec_active = false;
        s_rec_task = NULL;
        fclose(f);
        free(s_rec_next_buf);  s_rec_next_buf = NULL;
        free(s_rec_write_buf); s_rec_write_buf = NULL;
        ESP_LOGE(TAG, "Failed to create MJPEG recorder task");
        xSemaphoreGive(s_rec_ctrl_mtx);
        return false;
    }

    ESP_LOGI(TAG, "MJPEG recording started: %s", filepath);
    xSemaphoreGive(s_rec_ctrl_mtx);
    return true;
}

void camera_stop_recording(void)
{
    if (!s_rec_active && s_rec_task == NULL) return;
    rec_ensure_mutexes();
    if (s_rec_ctrl_mtx) xSemaphoreTake(s_rec_ctrl_mtx, portMAX_DELAY);

    s_rec_stop_req = true;
    TaskHandle_t t = s_rec_task;
    if (t) xTaskNotifyGive(t);
    for (int i = 0; i < 200 && s_rec_task != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));

    s_rec_active = false;
    s_rec_next_full = false;
    if (s_rec_task == NULL) {
        free(s_rec_next_buf);  s_rec_next_buf = NULL;
        free(s_rec_write_buf); s_rec_write_buf = NULL;
    }
    if (s_rec_ctrl_mtx) xSemaphoreGive(s_rec_ctrl_mtx);
}

bool camera_toggle_recording(void)
{
    if (camera_is_recording()) {
        camera_stop_recording();
        return false;
    }
    return camera_start_recording();
}

bool camera_is_recording(void)
{
    return s_rec_active;
}

static void frame_complete(int xi, uint32_t len)
{
    cam_reasm_t *r = &s_x[xi].r;
    portENTER_CRITICAL(&s_mux);
    uint8_t *t = s_ready_buf; s_ready_buf = r->buf; r->buf = t;
    s_ready_len = len;
    new_frame_ready = true;
    portEXIT_CRITICAL(&s_mux);
    s_x[xi].frames++;
    s_frames_total++;
    s_last_frame_ms = now_ms();
}

static void feed_chunk(int xi, bool has_id, uint32_t id, uint16_t idx, uint16_t total,
                       uint16_t chunk_size, const uint8_t *data, uint16_t len)
{
    s_x[xi].pkts++;
    uint32_t out = 0;
    cam_reasm_result_t res = cam_reasm_push(&s_x[xi].r, has_id, id, idx, total, chunk_size, data, len, &out);
    if (res == CAM_REASM_FRAME_DONE) {
        if (s_rec_active && !s_rec_next_full && s_rec_copy_mtx &&
            xSemaphoreTake(s_rec_copy_mtx, 0) == pdTRUE) {
            if (s_rec_active && !s_rec_next_full && s_rec_next_buf && out <= CAM_MAX_JPEG_BYTES) {
                memcpy(s_rec_next_buf, s_x[xi].r.buf, out);
                s_rec_next_len = out;
                s_rec_next_full = true;
                if (s_rec_task) xTaskNotifyGive(s_rec_task);
            }
            xSemaphoreGive(s_rec_copy_mtx);
        }
        frame_complete(xi, out);
    } else if (res == CAM_REASM_REJECTED) {
        uint32_t bad = s_x[xi].r.chunks_bad;
        if (bad == 1 || (bad % 500) == 0) {
            ESP_LOGW(TAG, "xport %d rejected chunk idx=%u total=%u len=%u (expected chunk=%u) [%u bad]",
                     xi, idx, total, len, chunk_size, (unsigned)bad);
        }
    }
}

static void handle_v2(int xi, const uint8_t *d, uint32_t n)
{
    if (n <= 12 || d[0] != 'C' || d[1] != 'V' || d[2] != 2) return;
    feed_chunk(xi, true, rd16(d + 4), rd16(d + 6), rd16(d + 8), rd16(d + 10), d + 12, (uint16_t)(n - 12));
}

void camera_rx_v2_packet(cam_transport_t xport, const uint8_t *data, uint16_t len)
{
    int xi = (xport == CAM_XPORT_WIFI_RAW) ? XI_RAW : (xport == CAM_XPORT_ESPNOW) ? XI_NOW : XI_BLE;
    handle_v2(xi, data, len);
}

static void wifi_promiscuous_rx_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (type != WIFI_PKT_DATA) return;
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    const uint8_t *p = pkt->payload;
    uint32_t len = pkt->rx_ctrl.sig_len;
    s_raw_seen++;

    if (len < 24 + 9) return;
    if (((p[0] >> 2) & 0x03) != 2) return;

    const uint8_t *dst = p + 4;
    if (memcmp(dst, s_watch_mac, 6) != 0 && memcmp(dst, BROADCAST_MAC, 6) != 0) return;

    uint32_t hdr = 24;
    if (p[0] & 0x80) hdr += 2;
    if ((p[1] & 0x03) == 0x03) hdr += 6;
    if (len <= hdr + 9) return;
    const uint8_t *c = p + hdr;
    uint32_t cl = len - hdr;

    if (c[0] == 'C' && c[1] == 'A' && c[2] == 'M') {
        uint16_t chunk_len = rd16(c + 7);
        if (9u + chunk_len > cl) return;
        feed_chunk(XI_RAW, false, 0, rd16(c + 3), rd16(c + 5), CAM_LEGACY_CHUNK, c + 9, chunk_len);
        return;
    }
    if (cl >= 12 && rd32(c) == CAM_ROBOT_MAGIC) {
        uint16_t chunk_len = rd16(c + 10);
        if (12u + chunk_len > cl) return;
        feed_chunk(XI_RAW, true, rd16(c + 4), rd16(c + 6), rd16(c + 8), CAM_ROBOT_CHUNK, c + 12, chunk_len);
        return;
    }
    if (c[0] == 'C' && c[1] == 'V') {
        s_x[XI_RAW].pkts++;
        handle_v2(XI_RAW, c, cl);
        return;
    }
#if CAM_DEBUG_DUMP
    static uint32_t last_dump = 0;
    uint32_t t = now_ms();
    if (t - last_dump > 1000) {
        last_dump = t;
        ESP_LOGI(TAG, "raw frame for us, unknown payload (len=%u): first bytes:", (unsigned)cl);
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, c, cl > 24 ? 24 : cl, ESP_LOG_INFO);
    }
#endif
}

static void raw_enable(void)
{
    esp_wifi_get_mac(WIFI_IF_STA, s_watch_mac);
    wifi_promiscuous_filter_t filter = { .filter_mask = WIFI_PROMIS_FILTER_MASK_DATA };
    esp_wifi_set_promiscuous_filter(&filter);
    esp_wifi_set_promiscuous_rx_cb(wifi_promiscuous_rx_cb);
    esp_err_t e = esp_wifi_set_promiscuous(true);
    if (e != ESP_OK) { ESP_LOGE(TAG, "promiscuous enable failed: %s", esp_err_to_name(e)); return; }
    s_raw_on = true;
    ESP_LOGI(TAG, "Wi-Fi raw ON (ch %d, mac %02x:%02x:%02x:%02x:%02x:%02x)", CAM_WIFI_CHANNEL,
             s_watch_mac[0], s_watch_mac[1], s_watch_mac[2], s_watch_mac[3], s_watch_mac[4], s_watch_mac[5]);
}

static void raw_disable(void)
{
    esp_wifi_set_promiscuous(false);
    s_raw_on = false;
}

static void esp_now_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    (void)info;
    if (len <= 0) return;
    if (len > 12 && data[0] == 'C' && data[1] == 'V') {
        if (!s_x[XI_NOW].r.buf) return;
        s_x[XI_NOW].pkts++;
        handle_v2(XI_NOW, data, (uint32_t)len);
        return;
    }
    if (len >= 9 && memcmp(data, "pyCAM_ACK", 9) == 0) {
        portENTER_CRITICAL(&s_mux);
        s_hs.flags |= HS_LEGACY_ACK;
        memcpy(s_hs.legacy_mac, info->src_addr, 6);
        portEXIT_CRITICAL(&s_mux);
        if (s_task) xTaskNotifyGive(s_task);
        return;
    }
    if (len == (int)sizeof(pairing_packet_t) && strncmp((const char *)data, "ROBOT_PAIR_REQ", 16) == 0) {
        const pairing_packet_t *pp = (const pairing_packet_t *)data;
        portENTER_CRITICAL(&s_mux);
        s_hs.flags |= HS_ROBOT_REQ;
        memcpy(s_hs.robot_mac, pp->mac_addr, 6);
        portEXIT_CRITICAL(&s_mux);
        if (s_task) xTaskNotifyGive(s_task);
    }
}

static void ensure_peer(const uint8_t *mac)
{
    if (esp_now_is_peer_exist(mac)) return;
    esp_now_peer_info_t pi = {0};
    memcpy(pi.peer_addr, mac, 6);
    pi.channel = 0;
    pi.ifidx = WIFI_IF_STA;
    pi.encrypt = false;
    esp_err_t e = esp_now_add_peer(&pi);
    if (e != ESP_OK) ESP_LOGW(TAG, "esp_now_add_peer failed: %s", esp_err_to_name(e));
}

static void now_enable(void)
{
    esp_err_t e = esp_now_init();
    if (e != ESP_OK) { ESP_LOGE(TAG, "esp_now_init failed: %s", esp_err_to_name(e)); return; }
    esp_now_register_recv_cb(esp_now_recv_cb);
    ensure_peer(BROADCAST_MAC);
    s_now_on = true;
    ESP_LOGI(TAG, "ESP-NOW ON");
}

static void now_disable(void)
{
    if (s_cam_known) {
        const char *stop = "pyCAM_STR_0";
        esp_now_send(s_cam_mac, (const uint8_t *)stop, strlen(stop));
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    esp_now_unregister_recv_cb();
    esp_now_deinit();
    s_cam_known = false;
    s_xp_sent = 0xFF;
    s_now_on = false;
}

static void service_handshakes(void)
{
    if (!s_now_on) return;
    uint8_t flags, lm[6], rm[6];
    portENTER_CRITICAL(&s_mux);
    flags = s_hs.flags; s_hs.flags = 0;
    memcpy(lm, s_hs.legacy_mac, 6); memcpy(rm, s_hs.robot_mac, 6);
    portEXIT_CRITICAL(&s_mux);

    if (flags & HS_LEGACY_ACK) {
        ESP_LOGI(TAG, "camera answered (pyCAM_ACK); requesting stream");
        ensure_peer(lm);
        memcpy(s_cam_mac, lm, 6); s_cam_known = true; s_hs_legacy_cnt++;
        s_xp_sent = 0xFF;
        const char *start = "pyCAM_STR_1";
        esp_now_send(lm, (const uint8_t *)start, strlen(start));
    }
    if (flags & HS_ROBOT_REQ) {
        ESP_LOGI(TAG, "robot pairing request; replying");
        ensure_peer(rm);
        pairing_packet_t reply;
        memset(&reply, 0, sizeof(reply));
        strcpy(reply.message, "WATCH_PAIR_ACK");
        esp_read_mac(reply.mac_addr, ESP_MAC_WIFI_STA);
        esp_now_send(rm, (const uint8_t *)&reply, sizeof(reply));
        s_hs_robot_cnt++;
    }
}

static void send_transport_request(void)
{
    if (!s_now_on || !s_cam_known) return;
    char msg[16];
    uint8_t m = s_want_mask & CAM_XPORT_ALL;
    int n = snprintf(msg, sizeof(msg), "pyCAM_XP_%u", (unsigned)m);
    if (esp_now_send(s_cam_mac, (const uint8_t *)msg, (size_t)n) == ESP_OK) s_xp_sent = m;
}

static void send_discovery(void)
{
    static bool toggle = false;
    if (!s_now_on) return;
    toggle = !toggle;
    const char *msg = toggle ? "pyCAR_DISCOVER" : "CV_HELLO";
    esp_now_send(BROADCAST_MAC, (const uint8_t *)msg, strlen(msg));
}

static bool alloc_xport_buf(int xi)
{
    if (s_x[xi].r.buf) return true;
    uint8_t *b = heap_caps_malloc(CAM_MAX_JPEG_BYTES, MALLOC_CAP_SPIRAM);
    if (!b) { ESP_LOGE(TAG, "PSRAM alloc failed for transport %d", xi); return false; }
    cam_reasm_init(&s_x[xi].r, b, CAM_MAX_JPEG_BYTES);
    return true;
}

static bool alloc_shared_bufs(void)
{
    if (!s_ready_buf)  s_ready_buf  = heap_caps_malloc(CAM_MAX_JPEG_BYTES, MALLOC_CAP_SPIRAM);
    if (!s_decode_buf) s_decode_buf = heap_caps_malloc(CAM_MAX_JPEG_BYTES, MALLOC_CAP_SPIRAM);
    if (!s_jd_pool)    s_jd_pool    = heap_caps_malloc(CAM_JD_POOL_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_map_x0) {
        uint16_t *m = heap_caps_malloc(CAM_SCALE_MAX_SRC * 4 * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (m) {
            s_map_x0 = m;
            s_map_x1 = m + CAM_SCALE_MAX_SRC;
            s_map_y0 = m + CAM_SCALE_MAX_SRC * 2;
            s_map_y1 = m + CAM_SCALE_MAX_SRC * 3;
        }
    }
    if (!s_ready_buf || !s_decode_buf || !s_jd_pool || !s_map_x0) {
        ESP_LOGE(TAG, "PSRAM alloc failed (frame buffers)");
        return false;
    }
    return true;
}

static void reconcile(uint8_t mask)
{
    if (mask && !alloc_shared_bufs()) mask = 0;

    bool want_raw = (mask & CAM_XPORT_WIFI_RAW) && alloc_xport_buf(XI_RAW);
    bool want_now_video = (mask & CAM_XPORT_ESPNOW) && alloc_xport_buf(XI_NOW);
    bool want_now = want_raw || want_now_video;
    bool want_ble = (mask & CAM_XPORT_BLE) && camera_ble_available() && alloc_xport_buf(XI_BLE);

    if (s_raw_on && !want_raw) raw_disable();
    if (s_now_on && !want_now) now_disable();
    if (s_ble_on && !want_ble) { camera_ble_stop(); s_ble_on = false; }

    bool need_radio = want_raw || want_now;
    if (need_radio && !s_radio) {
        if (wifi_app_radio_acquire(CAM_WIFI_CHANNEL) == ESP_OK) s_radio = true;
        else { want_raw = false; want_now = false; }
    }
    if (s_radio && !need_radio) { wifi_app_radio_release(); s_radio = false; }

    if (s_radio && want_raw && !s_raw_on) raw_enable();
    if (s_radio && want_now && !s_now_on) now_enable();
    if (want_ble && !s_ble_on) { camera_ble_start(); s_ble_on = true; }
}

static void cam_task(void *arg)
{
    (void)arg;
    bool running = false;
    uint32_t tick = 0, last_log = 0;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, running ? pdMS_TO_TICKS(500) : portMAX_DELAY);

        bool want = s_want_run;
        if (want && !running) {
            running = true;
            s_last_frame_ms = 0; s_frames_total = 0; s_raw_seen = 0; s_decode_err = 0;
            for (int i = 0; i < XI_COUNT; i++) { s_x[i].pkts = 0; s_x[i].frames = 0; }
            new_frame_ready = false;
            ESP_LOGI(TAG, "stream start, transports=%s", camera_transports_name(s_want_mask));
        }

        reconcile(want ? s_want_mask : 0);

        if (!want) {
            if (running) {
                running = false;
                camera_stop_recording();
                ESP_LOGI(TAG, "stream stopped");
            }
            continue;
        }

        service_handshakes();

        tick++;
        if ((tick & 1) == 0 && !is_camera_connected()) send_discovery();
        if (s_cam_known && s_xp_sent != (s_want_mask & CAM_XPORT_ALL)) send_transport_request();

        uint32_t t = now_ms();
        if (t - last_log > 5000) {
            last_log = t;
            s_xp_sent = 0xFF;
            ESP_LOGI(TAG, "raw seen=%u pkts=%u fr=%u | now pkts=%u fr=%u | ble pkts=%u fr=%u | decode_err=%u",
                     (unsigned)s_raw_seen, (unsigned)s_x[XI_RAW].pkts, (unsigned)s_x[XI_RAW].frames,
                     (unsigned)s_x[XI_NOW].pkts, (unsigned)s_x[XI_NOW].frames,
                     (unsigned)s_x[XI_BLE].pkts, (unsigned)s_x[XI_BLE].frames, (unsigned)s_decode_err);
        }
    }
}

static void ensure_task(void)
{
    if (s_task) return;
    if (xTaskCreate(cam_task, "cam_task", 4608, NULL, 5, &s_task) != pdPASS) {
        s_task = NULL;
        ESP_LOGE(TAG, "failed to create camera task");
    }
}

void start_camera_stream(void)
{
    ensure_task();
    s_want_run = true;
    if (s_task) xTaskNotifyGive(s_task);
}

void stop_camera_stream(void)
{
    if (!s_want_run) return;
    s_want_run = false;
    if (s_task) xTaskNotifyGive(s_task);
}

void camera_set_transports(uint8_t mask)
{
    mask &= CAM_XPORT_ALL;
    if (mask == 0) mask = CAM_XPORT_ALL;
    s_want_mask = mask;
    if (s_task) xTaskNotifyGive(s_task);
}

uint8_t camera_get_transports(void) { return s_want_mask; }

uint8_t camera_cycle_transports(void)
{
    static const uint8_t order[] = { CAM_XPORT_ALL, CAM_XPORT_WIFI_RAW, CAM_XPORT_ESPNOW, CAM_XPORT_BLE };
    uint8_t cur = s_want_mask, next = CAM_XPORT_ALL;
    for (unsigned i = 0; i < sizeof(order); i++) {
        if (order[i] == cur) {
            for (unsigned k = 1; k <= sizeof(order); k++) {
                uint8_t cand = order[(i + k) % sizeof(order)];
                if (cand == CAM_XPORT_BLE && !camera_ble_available()) continue;
                next = cand; break;
            }
            break;
        }
    }
    camera_set_transports(next);
    return next;
}

const char *camera_transports_name(uint8_t mask)
{
    switch (mask & CAM_XPORT_ALL) {
        case CAM_XPORT_ALL:      return "ALL";
        case CAM_XPORT_WIFI_RAW: return "Wi-Fi raw";
        case CAM_XPORT_ESPNOW:   return "ESP-NOW";
        case CAM_XPORT_BLE:      return "BLE";
        case CAM_XPORT_WIFI_RAW | CAM_XPORT_ESPNOW: return "Wi-Fi raw+ESP-NOW";
        case CAM_XPORT_WIFI_RAW | CAM_XPORT_BLE:    return "Wi-Fi raw+BLE";
        case CAM_XPORT_ESPNOW   | CAM_XPORT_BLE:    return "ESP-NOW+BLE";
        default: return "none";
    }
}

const char *camera_diag_text(void)
{
    static char b[512];
    uint8_t m = s_want_mask;
    int n = snprintf(b, sizeof(b), "Mode: %s\n", camera_transports_name(m));
    if (m & CAM_XPORT_WIFI_RAW)
        n += snprintf(b + n, sizeof(b) - n, "Wi-Fi raw: heard %u, ours %u, frames %u (drop %u, bad %u)\n",
                      (unsigned)s_raw_seen, (unsigned)s_x[XI_RAW].pkts, (unsigned)s_x[XI_RAW].frames,
                      (unsigned)s_x[XI_RAW].r.frames_dropped, (unsigned)s_x[XI_RAW].r.chunks_bad);
    if (m & (CAM_XPORT_ESPNOW | CAM_XPORT_WIFI_RAW))
        n += snprintf(b + n, sizeof(b) - n, "ESP-NOW: pkts %u, frames %u (drop %u, bad %u), hs %u/%u\n",
                      (unsigned)s_x[XI_NOW].pkts, (unsigned)s_x[XI_NOW].frames,
                      (unsigned)s_x[XI_NOW].r.frames_dropped, (unsigned)s_x[XI_NOW].r.chunks_bad,
                      (unsigned)s_hs_legacy_cnt, (unsigned)s_hs_robot_cnt);
    if (m & CAM_XPORT_BLE)
        n += snprintf(b + n, sizeof(b) - n, "BLE: %s, pkts %u, frames %u (drop %u, bad %u)\n",
                      camera_ble_state(), (unsigned)s_x[XI_BLE].pkts, (unsigned)s_x[XI_BLE].frames,
                      (unsigned)s_x[XI_BLE].r.frames_dropped, (unsigned)s_x[XI_BLE].r.chunks_bad);
    if (s_decode_err) snprintf(b + n, sizeof(b) - n, "decode errors: %u\n", (unsigned)s_decode_err);
    return b;
}