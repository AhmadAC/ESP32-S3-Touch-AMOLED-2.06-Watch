// File: Smartwatch_OS/main/app_recorder.c
//
// Voice recorder: dual-microphone ES7210 -> 16 kHz / 16-bit mono WAV on the TF card
// (/sdcard/Recordings/REC_YYYYMMDD_HHMMSS.wav, or 8.3 fallback /sdcard/REC/RHHMMSS.WAV).
//
// The microphones sit behind an ES7210 ADC that shares the I2S bus (MCLK 16, BCLK 41, WS 45, DIN 42) and the
// I2C bus with the speaker codec, so this app takes the I2S port for itself while it is open (and stops any
// paused MP3 or refuses to start while media is actively playing).
#include "apps_hub.h"
#include "file_explorer.h"
#include "mp3_player.h"
#include "sd_card.h"
#include "bsp/esp-bsp.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#if __has_include("es7210_adc.h")
#include "es7210_adc.h"
#endif
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "task_util.h"
#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static const char *TAG = "APP_REC";

#define REC_RATE          16000
#define REC_MIC_GAIN_DB   30.0f          // ES7210 gain: 24..36 dB is the useful range
#define REC_FRAMES        512            // frames per read (32 ms)
#define REC_WBUF          8192           // bytes per SD write
#define REC_DIR           SD_MOUNT_POINT "/Recordings"
#define REC_DIR_83        SD_MOUNT_POINT "/REC"

typedef enum { REC_IDLE, REC_STARTING, REC_RECORDING, REC_ERROR } rec_state_t;

static volatile rec_state_t s_state = REC_IDLE;
static volatile bool s_stop = false;
static volatile uint32_t s_samples = 0;       // mono samples written
static volatile int s_level = 0;              // peak of the last block, 0..32767
static char s_path[64];
static char s_err[64];
static TaskHandle_t s_task = NULL;

static lv_obj_t *s_btn, *s_btn_lbl, *s_time_lbl, *s_bar, *s_info_lbl;
static lv_timer_t *s_timer = NULL;
static bool s_open = false;

bool app_recorder_busy(void) { return s_task != NULL; }

static const char *display_rel_path(const char *path) {
    size_t mlen = strlen(SD_MOUNT_POINT);
    if (strncmp(path, SD_MOUNT_POINT "/", mlen + 1) == 0) return path + mlen + 1;
    return path;
}

// ---- WAV header -------------------------------------------------------------
static void wav_header(uint8_t h[44], uint32_t data_bytes) {
    uint32_t riff = 36 + data_bytes, rate = REC_RATE, brate = REC_RATE * 2;
    memcpy(h, "RIFF", 4);  memcpy(h + 4, &riff, 4);
    memcpy(h + 8, "WAVEfmt ", 8);
    uint32_t fmt_len = 16; memcpy(h + 16, &fmt_len, 4);
    uint16_t pcm = 1, ch = 1, align = 2, bits = 16;
    memcpy(h + 20, &pcm, 2); memcpy(h + 22, &ch, 2);
    memcpy(h + 24, &rate, 4); memcpy(h + 28, &brate, 4);
    memcpy(h + 32, &align, 2); memcpy(h + 34, &bits, 2);
    memcpy(h + 36, "data", 4); memcpy(h + 40, &data_bytes, 4);
}

static void patch_header(FILE *f, uint32_t data_bytes) {
    uint8_t h[44];
    wav_header(h, data_bytes);
    long pos = ftell(f);
    fseek(f, 0, SEEK_SET);
    fwrite(h, 1, sizeof(h), f);
    fseek(f, pos, SEEK_SET);
    fflush(f);
}

static bool ensure_dir(const char *dir) {
    struct stat st;
    if (stat(dir, &st) == 0) {
        if (S_ISDIR(st.st_mode)) return true;
        ESP_LOGW(TAG, "%s exists and is not a directory", dir);
        return false;
    }
    if (mkdir(dir, 0777) == 0 || errno == EEXIST) return true;
    ESP_LOGW(TAG, "mkdir(%s) failed: errno=%d (%s)", dir, errno, strerror(errno));
    return false;
}

static FILE *open_recording_file(void) {
    time_t now;
    struct tm tm;
    time(&now);
    localtime_r(&now, &tm);

    // Primary path: Long File Name (/sdcard/Recordings/REC_YYYYMMDD_HHMMSS.wav)
    if (ensure_dir(REC_DIR)) {
        snprintf(s_path, sizeof(s_path), REC_DIR "/REC_%04d%02d%02d_%02d%02d%02d.wav",
                 tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
        FILE *f = fopen(s_path, "wb");
        if (f) return f;
        ESP_LOGW(TAG, "fopen(%s) failed: errno=%d (%s)", s_path, errno, strerror(errno));
    }

    // Fallback 8.3 path in case FatFs LFN is disabled in sdkconfig
    const char *dir83 = ensure_dir(REC_DIR_83) ? REC_DIR_83 : SD_MOUNT_POINT;
    for (int i = 0; i < 10; i++) {
        if (i == 0) {
            snprintf(s_path, sizeof(s_path), "%s/R%02d%02d%02d.WAV",
                     dir83, tm.tm_hour, tm.tm_min, tm.tm_sec);
        } else {
            snprintf(s_path, sizeof(s_path), "%s/R%02d%02d_%d.WAV",
                     dir83, tm.tm_min, tm.tm_sec, i);
        }
        struct stat st;
        if (i > 0 && stat(s_path, &st) == 0) continue;
        FILE *f = fopen(s_path, "wb");
        if (f) {
            ESP_LOGI(TAG, "using 8.3 fallback path: %s", s_path);
            return f;
        }
        ESP_LOGE(TAG, "fopen(%s) failed: errno=%d (%s)", s_path, errno, strerror(errno));
    }

    snprintf(s_err, sizeof(s_err), "SD file err (%d)", errno);
    s_path[0] = 0;
    return NULL;
}

// ---- microphone -------------------------------------------------------------
typedef struct {
    i2s_chan_handle_t rx;
    const audio_codec_ctrl_if_t *ctrl;
    const audio_codec_if_t *codec;
    const audio_codec_data_if_t *data;
    esp_codec_dev_handle_t dev;
} mic_t;

static uint8_t probe_es7210_addr8(i2c_master_bus_handle_t bus) {
    static const uint8_t addrs7[] = { 0x40, 0x41 };
    for (size_t i = 0; i < sizeof(addrs7); i++) {
        if (i2c_master_probe(bus, addrs7[i], 100) == ESP_OK) {
            ESP_LOGI(TAG, "ES7210 responded on I2C 0x%02X", addrs7[i]);
            return (uint8_t)(addrs7[i] << 1);
        }
    }
#ifdef ES7210_CODEC_DEFAULT_ADDR
    return ES7210_CODEC_DEFAULT_ADDR;
#else
    return 0x80;
#endif
}

static bool mic_open(mic_t *m) {
    memset(m, 0, sizeof(*m));
    audio_out_release();                                   // the speaker path owns the I2S port otherwise

    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (!bus) { bsp_i2c_init(); bus = bsp_i2c_get_handle(); }
    if (!bus) {
        ESP_LOGE(TAG, "mic_open: no I2C bus");
        snprintf(s_err, sizeof(s_err), "no I2C bus");
        return false;
    }

    uint8_t addr8 = probe_es7210_addr8(bus);
    if (i2c_master_probe(bus, (uint8_t)(addr8 >> 1), 100) != ESP_OK) {
        ESP_LOGE(TAG, "mic_open: ES7210 not responding on I2C (0x40/0x41)");
        snprintf(s_err, sizeof(s_err), "mic chip not found");
        return false;
    }

    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = 6;
    cc.dma_frame_num = REC_FRAMES / 2;
    esp_err_t err = i2s_new_channel(&cc, NULL, &m->rx);
    for (int shrink = 0; err != ESP_OK && shrink < 3; shrink++) {     // DMA RAM is tight: ask for smaller buffers
        m->rx = NULL;
        cc.dma_desc_num--;
        cc.dma_frame_num /= 2;
        ESP_LOGW(TAG, "mic_open: retry with %u x %u frames", (unsigned)cc.dma_desc_num, (unsigned)cc.dma_frame_num);
        err = i2s_new_channel(&cc, NULL, &m->rx);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mic_open: i2s_new_channel failed: %s", esp_err_to_name(err));
        m->rx = NULL;
        snprintf(s_err, sizeof(s_err), "I2S busy");
        return false;
    }
    i2s_std_config_t sc = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(REC_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = { .mclk = GPIO_NUM_16, .bclk = GPIO_NUM_41, .ws = GPIO_NUM_45,
                      .dout = I2S_GPIO_UNUSED, .din = GPIO_NUM_42 },
    };
    err = i2s_channel_init_std_mode(m->rx, &sc);
    if (err == ESP_OK) err = i2s_channel_enable(m->rx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mic_open: I2S init/enable failed: %s", esp_err_to_name(err));
        snprintf(s_err, sizeof(s_err), "I2S init failed");
        return false;
    }

    audio_codec_i2c_cfg_t ic = { .port = 0, .addr = addr8, .bus_handle = bus };
    m->ctrl = audio_codec_new_i2c_ctrl(&ic);
    es7210_codec_cfg_t ec = { .ctrl_if = m->ctrl, .mic_selected = ES7210_SEL_MIC1 | ES7210_SEL_MIC2 };
    m->codec = es7210_codec_new(&ec);
    audio_codec_i2s_cfg_t dc = { .port = I2S_NUM_0, .rx_handle = m->rx };
    m->data = audio_codec_new_i2s_data(&dc);
    if (!m->ctrl || !m->codec || !m->data) {
        ESP_LOGE(TAG, "mic_open: codec iface failed (ctrl=%p codec=%p data=%p)",
                 (void *)m->ctrl, (void *)m->codec, (void *)m->data);
        snprintf(s_err, sizeof(s_err), "mic chip init failed");
        return false;
    }

    esp_codec_dev_cfg_t cfg = { .dev_type = ESP_CODEC_DEV_TYPE_IN, .codec_if = m->codec, .data_if = m->data };
    m->dev = esp_codec_dev_new(&cfg);
    if (!m->dev) {
        ESP_LOGE(TAG, "mic_open: esp_codec_dev_new failed");
        snprintf(s_err, sizeof(s_err), "codec dev failed");
        return false;
    }
    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel = 2,
        .sample_rate = REC_RATE,
#ifdef ESP_CODEC_DEV_MAKE_CHANNEL_MASK
        .channel_mask = ESP_CODEC_DEV_MAKE_CHANNEL_MASK(0) | ESP_CODEC_DEV_MAKE_CHANNEL_MASK(1),
#endif
    };
    int rc = esp_codec_dev_open(m->dev, &fs);
    if (rc != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "mic_open: esp_codec_dev_open failed (%d)", rc);
        snprintf(s_err, sizeof(s_err), "mic open failed");
        return false;
    }
    esp_codec_dev_set_in_gain(m->dev, REC_MIC_GAIN_DB);
    return true;
}

static void mic_close(mic_t *m) {
    if (m->dev) { esp_codec_dev_close(m->dev); esp_codec_dev_delete(m->dev); }
    if (m->data) audio_codec_delete_data_if(m->data);
    if (m->codec) audio_codec_delete_codec_if(m->codec);
    if (m->ctrl) audio_codec_delete_ctrl_if(m->ctrl);
    if (m->rx) { i2s_channel_disable(m->rx); i2s_del_channel(m->rx); }
    memset(m, 0, sizeof(*m));
}

// ---- recording task ---------------------------------------------------------
static void rec_task(void *arg) {
    (void)arg;
    mic_t mic;
    memset(&mic, 0, sizeof(mic));
    FILE *f = NULL;
    int16_t *in = heap_caps_malloc(REC_FRAMES * 4, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!in) in = heap_caps_malloc(REC_FRAMES * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);   // the I2S driver copies into it
    uint8_t *wb = heap_caps_malloc(REC_WBUF, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!wb) wb = malloc(REC_WBUF);
    size_t wfill = 0;
    uint32_t data_bytes = 0;
    int64_t last_patch = 0;
    bool ok = in && wb;
    if (!ok) {
        ESP_LOGE(TAG, "rec_task: OOM (in=%p wb=%p, int_free=%u)",
                 (void *)in, (void *)wb, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        snprintf(s_err, sizeof(s_err), "out of memory");
    }

    if (ok && !sd_card_mount()) {
        ESP_LOGE(TAG, "rec_task: SD card mount failed");
        snprintf(s_err, sizeof(s_err), "SD card not found");
        ok = false;
    }
    if (ok) {
        f = open_recording_file();
        if (!f) ok = false;
    }
    if (ok) {
        uint8_t h[44];
        wav_header(h, 0);
        if (fwrite(h, 1, sizeof(h), f) != sizeof(h)) {
            ESP_LOGE(TAG, "rec_task: header write failed: errno=%d (%s)", errno, strerror(errno));
            snprintf(s_err, sizeof(s_err), "SD write failed");
            ok = false;
        } else {
            ok = mic_open(&mic);
        }
        if (!ok) {
            fclose(f);
            f = NULL;
            if (s_path[0]) unlink(s_path);
            s_path[0] = 0;
        }
    }

    if (ok) {
        s_samples = 0;
        s_state = REC_RECORDING;
        ESP_LOGI(TAG, "recording to %s", s_path);
        last_patch = esp_timer_get_time();
        while (!s_stop) {
            int rc = esp_codec_dev_read(mic.dev, in, REC_FRAMES * 4);
            if (rc != ESP_CODEC_DEV_OK) {
                ESP_LOGE(TAG, "esp_codec_dev_read failed (%d)", rc);
                snprintf(s_err, sizeof(s_err), "microphone read failed");
                ok = false;
                break;
            }
            int peak = 0;
            int16_t *out = (int16_t *)(wb + wfill);
            for (int i = 0; i < REC_FRAMES; i++) {
                int m = ((int)in[2 * i] + (int)in[2 * i + 1]) / 2;   // both microphones -> mono
                out[i] = (int16_t)m;
                int a = m < 0 ? -m : m;
                if (a > peak) peak = a;
            }
            s_level = peak;
            wfill += REC_FRAMES * 2;
            s_samples += REC_FRAMES;
            if (wfill + REC_FRAMES * 2 > REC_WBUF) {
                if (fwrite(wb, 1, wfill, f) != wfill) {
                    ESP_LOGE(TAG, "SD write failed: errno=%d (%s)", errno, strerror(errno));
                    snprintf(s_err, sizeof(s_err), "SD write failed (full?)");
                    ok = false;
                    break;
                }
                data_bytes += (uint32_t)wfill;
                wfill = 0;
                if (esp_timer_get_time() - last_patch > 5000000) {  // keep the header valid in case power dies
                    patch_header(f, data_bytes);
                    last_patch = esp_timer_get_time();
                }
            }
        }
        if (wfill && ok) {
            if (fwrite(wb, 1, wfill, f) == wfill) {
                data_bytes += (uint32_t)wfill;
            } else {
                ESP_LOGE(TAG, "final SD write failed: errno=%d (%s)", errno, strerror(errno));
                snprintf(s_err, sizeof(s_err), "SD write failed");
                ok = false;
            }
        }
    }

    if (f) {
        patch_header(f, data_bytes);
        fclose(f);
        ESP_LOGI(TAG, "saved %s (%u bytes of audio)", s_path, (unsigned)data_bytes);
    }
    mic_close(&mic);
    free(in);
    free(wb);
    s_state = ok ? REC_IDLE : REC_ERROR;
    s_level = 0;
    s_task = NULL;
}

// ---- UI ---------------------------------------------------------------------
static void rec_toggle_cb(lv_event_t *e) {
    (void)e;
    if (s_state == REC_RECORDING) { s_stop = true; return; }
    if (s_task != NULL) return;                                   // previous recording still closing
    if (mp3_player_is_playing() || file_explorer_media_active()) {
        snprintf(s_err, sizeof(s_err), "Stop playback first");
        s_state = REC_ERROR;
        return;
    }
    if (mp3_player_is_open()) mp3_player_stop_audio();            // release I2S if MP3 player was paused
    s_err[0] = 0;
    s_stop = false;
    s_samples = 0;
    s_state = REC_STARTING;
    if (media_task_run(rec_task, NULL, 3, &s_task) != pdPASS) {
        ESP_LOGE(TAG, "cannot start the recorder job (int_free=%u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        snprintf(s_err, sizeof(s_err), "recorder is busy");
        s_state = REC_ERROR;
    }
}

static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    if (!s_open) return;
    rec_state_t st = s_state;
    uint32_t secs = s_samples / REC_RATE;
    lv_label_set_text_fmt(s_time_lbl, "%02u:%02u", (unsigned)(secs / 60), (unsigned)(secs % 60));

    bool rec = (st == REC_RECORDING);
    lv_obj_set_style_bg_color(s_btn, rec ? lv_color_hex(0x37474F) : lv_color_hex(0xE53935), 0);
    lv_label_set_text(s_btn_lbl, rec ? LV_SYMBOL_STOP : LV_SYMBOL_AUDIO);
    lv_bar_set_value(s_bar, rec ? (s_level * 100 / 32767) : 0, LV_ANIM_OFF);

    if (st == REC_RECORDING) {
        lv_label_set_text_fmt(s_info_lbl, "%s\n%u KB", display_rel_path(s_path), (unsigned)(s_samples * 2 / 1024));
    } else if (st == REC_STARTING) {
        lv_label_set_text(s_info_lbl, "Starting...");
    } else if (st == REC_ERROR) {
        lv_label_set_text_fmt(s_info_lbl, "Error: %s", s_err);
    } else if (s_path[0]) {
        lv_label_set_text_fmt(s_info_lbl, "Saved\n%s", display_rel_path(s_path));
    } else {
        lv_label_set_text(s_info_lbl, "Tap the red button to record.\nFiles are saved in /Recordings\nand play in the Files app.");
    }
}

static void on_close(void) {
    s_open = false;
    s_stop = true;                                    // the task finishes the file in the background
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
}

void apps_open_recorder(lv_event_t *e) {
    (void)e;
    lv_obj_t *root = apps_begin("Recorder", lv_color_hex(0xEF5350), on_close, false);
    if (!root) return;
    s_open = true;
    if (s_task == NULL) { s_state = REC_IDLE; s_path[0] = 0; s_err[0] = 0; }

    s_time_lbl = lv_label_create(root);
    lv_obj_set_style_text_font(s_time_lbl, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_time_lbl, lv_color_white(), 0);
    lv_obj_set_width(s_time_lbl, 410);
    lv_obj_set_style_text_align(s_time_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_time_lbl, 0, 90);
    lv_label_set_text(s_time_lbl, "00:00");

    s_btn = lv_button_create(root);
    lv_obj_set_size(s_btn, 150, 150);
    lv_obj_set_pos(s_btn, 130, 170);
    lv_obj_set_style_radius(s_btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_btn, lv_color_hex(0xE53935), 0);
    lv_obj_set_style_bg_opa(s_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_shadow_width(s_btn, 0, 0);
    s_btn_lbl = lv_label_create(s_btn);
    lv_obj_set_style_text_font(s_btn_lbl, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_btn_lbl, lv_color_white(), 0);
    lv_label_set_text(s_btn_lbl, LV_SYMBOL_AUDIO);
    lv_obj_center(s_btn_lbl);
    lv_obj_add_event_cb(s_btn, rec_toggle_cb, LV_EVENT_CLICKED, NULL);

    s_bar = lv_bar_create(root);
    lv_obj_set_size(s_bar, 340, 16);
    lv_obj_set_pos(s_bar, 35, 344);
    lv_bar_set_range(s_bar, 0, 100);
    lv_obj_set_style_bg_color(s_bar, lv_color_hex(0x2A3342), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_bar, lv_color_hex(0x66BB6A), LV_PART_INDICATOR);

    s_info_lbl = lv_label_create(root);
    lv_obj_set_style_text_font(s_info_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_info_lbl, lv_color_hex(0x9AA5B8), 0);
    lv_obj_set_style_text_align(s_info_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_info_lbl, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(s_info_lbl, 370);
    lv_obj_set_pos(s_info_lbl, 20, 384);

    s_timer = lv_timer_create(ui_timer_cb, 100, NULL);
    ui_timer_cb(NULL);
}