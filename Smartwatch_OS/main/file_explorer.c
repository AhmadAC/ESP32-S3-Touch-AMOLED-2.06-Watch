// File: Smartwatch_OS/main/file_explorer.c
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <dirent.h>
#include <sys/stat.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "bsp/esp-bsp.h"
#include "rom/tjpgd.h"

#include "file_explorer.h"
#include "camera_recv.h"
#include "sd_card.h"
#include "volume.h"
#include "ui_app.h"
#include "image_viewer.h"
#include "mp3_player.h"
#include "video_player.h"
#include "file_browser.h"
#include "verbose_log.h"
#include "task_util.h"

static const char *TAG = "FILE_EXPLORER";

static i2s_chan_handle_t tx_chan = NULL;

static lv_obj_t * explorer_container = NULL;
static lv_obj_t * file_list = NULL;
static lv_obj_t * text_viewer = NULL;
static lv_obj_t * img_viewer = NULL;

static i2c_master_dev_handle_t es8311_handle = NULL;
static volatile bool s_codec_ready = false;
static volatile bool s_boost = false;      // beeper.c: full volume, ignore mute
static SemaphoreHandle_t s_i2s_mtx = NULL;

static volatile bool wav_playing = false;
static TaskHandle_t wav_task_handle = NULL;

static volatile bool mjpeg_playing = false;
static TaskHandle_t mjpeg_task_handle = NULL;
static lv_obj_t *canvas_img = NULL;
static uint8_t *mjpeg_canvas_buf = NULL;

typedef struct {
    uint32_t sample_rate;
    uint32_t frequency;
    uint32_t duration_ms;
    uint8_t wave_type;
} test_tone_config_t;

static bool init_es8311_device(void) {
    if (es8311_handle != NULL) return true;
    
    ESP_LOGI(TAG, "[I2C Config] Locating I2C Master Bus...");
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (bus == NULL) {
        ESP_LOGI(TAG, "[I2C Config] Bus uninitialized, running bsp_i2c_init()...");
        bsp_i2c_init();
        bus = bsp_i2c_get_handle();
    }
    if (bus == NULL) {
        ESP_LOGE(TAG, "[I2C Config] Failed to retrieve valid I2C master bus handle.");
        return false;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x18,
        .scl_speed_hz = 100000,
    };

    ESP_LOGI(TAG, "[I2C Config] Registering ES8311 device onto I2C bus at 7-bit addr: 0x18");
    if (i2c_master_bus_add_device(bus, &dev_cfg, &es8311_handle) == ESP_OK) {
        ESP_LOGI(TAG, "[I2C Config] ES8311 I2C device attached successfully.");
        return true;
    }
    ESP_LOGE(TAG, "[I2C Config] Failed to attach ES8311 to I2C bus.");
    return false;
}

static bool es8311_write_reg(uint8_t reg, uint8_t val) {
    if (!init_es8311_device()) return false;
    uint8_t data[2] = { reg, val };
    esp_err_t err = i2c_master_transmit(es8311_handle, data, 2, 100);
    if (err == ESP_OK) {
        ESP_LOGD(TAG, "[Codec Register Write] Write Reg [0x%02X] = 0x%02X (OK)", reg, val);
        return true;
    } else {
        ESP_LOGE(TAG, "[Codec Register Write] Write Reg [0x%02X] = 0x%02X FAILED! Error code: %d", reg, val, err);
        return false;
    }
}

static bool es8311_read_reg(uint8_t reg, uint8_t *val) {
    if (!init_es8311_device()) return false;
    esp_err_t err = i2c_master_transmit_receive(es8311_handle, &reg, 1, val, 1, 100);
    if (err == ESP_OK) {
        ESP_LOGD(TAG, "[Codec Register Read] Read Reg [0x%02X] -> 0x%02X", reg, *val);
        return true;
    } else {
        ESP_LOGE(TAG, "[Codec Register Read] Read Reg [0x%02X] FAILED! Error code: %d", reg, err);
        return false;
    }
}

struct _coeff_div {
    uint32_t mclk;
    uint32_t rate;
    uint8_t pre_div;
    uint8_t pre_multi;
    uint8_t adc_div;
    uint8_t dac_div;
    uint8_t fs_mode;
    uint8_t lrck_h;
    uint8_t lrck_l;
    uint8_t bclk_div;
    uint8_t adc_osr;
    uint8_t dac_osr;
};

static const struct _coeff_div coeff_div[] = {
    {12288000, 8000, 0x06, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {18432000, 8000, 0x03, 0x01, 0x03, 0x03, 0x00, 0x05, 0xff, 0x18, 0x10, 0x10},
    {16384000, 8000, 0x08, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {8192000, 8000, 0x04, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {6144000, 8000, 0x03, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {4096000, 8000, 0x02, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {3072000, 8000, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {2048000, 8000, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1536000, 8000, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1024000, 8000, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},

    {11289600, 11025, 0x04, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {5644800, 11025, 0x02, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {2822400, 11025, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1411200, 11025, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},

    {12288000, 12000, 0x04, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {6144000, 12000, 0x02, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {3072000, 12000, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1536000, 12000, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},

    {12288000, 16000, 0x03, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {18432000, 16000, 0x03, 0x01, 0x03, 0x03, 0x00, 0x02, 0xff, 0x0c, 0x10, 0x10},
    {16384000, 16000, 0x04, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {8192000, 16000, 0x02, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {6144000, 16000, 0x03, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {4096000, 16000, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {3072000, 16000, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {2048000, 16000, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1536000, 16000, 0x03, 0x03, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1024000, 16000, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},

    {11289600, 22050, 0x02, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {5644800, 22050, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {2822400, 22050, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1411200, 22050, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {705600, 22050, 0x01, 0x03, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},

    {12288000, 24000, 0x02, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {18432000, 24000, 0x03, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {6144000, 24000, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {3072000, 24000, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1536000, 24000, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},

    {12288000, 32000, 0x03, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {18432000, 32000, 0x03, 0x02, 0x03, 0x03, 0x00, 0x02, 0xff, 0x0c, 0x10, 0x10},
    {16384000, 32000, 0x02, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {8192000, 32000, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {6144000, 32000, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {4096000, 32000, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {3072000, 32000, 0x03, 0x03, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {2048000, 32000, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1536000, 32000, 0x03, 0x03, 0x01, 0x01, 0x01, 0x00, 0x7f, 0x02, 0x10, 0x10},
    {1024000, 32000, 0x01, 0x03, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},

    {11289600, 44100, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {5644800, 44100, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {2822400, 44100, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1411200, 44100, 0x01, 0x03, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},

    {12288000, 48000, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {18432000, 48000, 0x03, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {6144000, 48000, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {3072000, 48000, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1536000, 48000, 0x01, 0x03, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},

    {12288000, 64000, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {18432000, 64000, 0x03, 0x02, 0x03, 0x03, 0x01, 0x01, 0x7f, 0x06, 0x10, 0x10},
    {16384000, 64000, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {8192000, 64000, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {6144000, 64000, 0x01, 0x02, 0x03, 0x03, 0x01, 0x01, 0x7f, 0x06, 0x10, 0x10},
    {4096000, 64000, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {3072000, 64000, 0x01, 0x03, 0x03, 0x03, 0x01, 0x01, 0x7f, 0x06, 0x10, 0x10},
    {2048000, 64000, 0x01, 0x03, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1536000, 64000, 0x01, 0x03, 0x01, 0x01, 0x01, 0x00, 0xbf, 0x03, 0x18, 0x18},
    {1024000, 64000, 0x01, 0x03, 0x01, 0x01, 0x01, 0x00, 0x7f, 0x02, 0x10, 0x10},

    {11289600, 88200, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {5644800, 88200, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {2822400, 88200, 0x01, 0x03, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1411200, 88200, 0x01, 0x03, 0x01, 0x01, 0x01, 0x00, 0x7f, 0x02, 0x10, 0x10},

    {12288000, 96000, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {18432000, 96000, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {6144000, 96000, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {3072000, 96000, 0x01, 0x03, 0x01, 0x01, 0x00, 0x00, 0xff, 0x04, 0x10, 0x10},
    {1536000, 96000, 0x01, 0x03, 0x01, 0x01, 0x01, 0x00, 0x7f, 0x02, 0x10, 0x10},
};

static int get_coeff(uint32_t mclk, uint32_t rate) {
    int size = sizeof(coeff_div) / sizeof(coeff_div[0]);
    for (int i = 0; i < size; i++) {
        if (coeff_div[i].rate == rate && coeff_div[i].mclk == mclk) {
            return i;
        }
    }
    return -1;
}

static esp_err_t es8311_sample_frequency_config(uint32_t mclk_frequency, uint32_t sample_frequency) {
    uint8_t regv;
    int coeff = get_coeff(mclk_frequency, sample_frequency);
    if (coeff < 0) {
        ESP_LOGE(TAG, "[Codec Clock] Unable to configure sample rate %luHz with %luHz MCLK", sample_frequency, mclk_frequency);
        return ESP_ERR_INVALID_ARG;
    }

    const struct _coeff_div *selected_coeff = &coeff_div[coeff];
    ESP_LOGI(TAG, "[Codec Clock] Match found in LUT! Setting pre_div=%u, pre_multi=%u, adc_div=%u, dac_div=%u", 
             selected_coeff->pre_div, selected_coeff->pre_multi, selected_coeff->adc_div, selected_coeff->dac_div);

    es8311_read_reg(0x02, &regv);
    regv &= 0x07;
    regv |= (selected_coeff->pre_div - 1) << 5;
    regv |= selected_coeff->pre_multi << 3;
    es8311_write_reg(0x02, regv);

    uint8_t reg03 = (selected_coeff->fs_mode << 6) | selected_coeff->adc_osr;
    es8311_write_reg(0x03, reg03);
    es8311_write_reg(0x04, selected_coeff->dac_osr);

    uint8_t reg05 = ((selected_coeff->adc_div - 1) << 4) | (selected_coeff->dac_div - 1);
    es8311_write_reg(0x05, reg05);

    es8311_read_reg(0x06, &regv);
    regv &= 0xE0;
    if (selected_coeff->bclk_div < 19) {
        regv |= (selected_coeff->bclk_div - 1) << 0;
    } else {
        regv |= (selected_coeff->bclk_div) << 0;
    }
    es8311_write_reg(0x06, regv);

    es8311_read_reg(0x07, &regv);
    regv &= 0xC0;
    regv |= selected_coeff->lrck_h << 0;
    es8311_write_reg(0x07, regv);
    es8311_write_reg(0x08, selected_coeff->lrck_l);

    return ESP_OK;
}

void init_es8311_codec(uint32_t sample_rate, uint16_t bits_per_sample) {
    ESP_LOGI(TAG, "[Codec Init] Starting ES8311 configuration process. Rate: %luHz, Bits: %d", sample_rate, bits_per_sample);
    
    es8311_write_reg(0x00, 0x1F); 
    vTaskDelay(pdMS_TO_TICKS(10));
    es8311_write_reg(0x00, 0x00); 
    vTaskDelay(pdMS_TO_TICKS(10));
    es8311_write_reg(0x00, 0x80);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    uint8_t reg01 = 0x3F;
    es8311_write_reg(0x01, reg01);
    
    uint8_t reg06;
    es8311_read_reg(0x06, &reg06);
    reg06 &= ~0x20;
    es8311_write_reg(0x06, reg06);
    
    uint32_t mclk_frequency = sample_rate * 256; 
    es8311_sample_frequency_config(mclk_frequency, sample_rate);
    
    uint8_t reg00;
    es8311_read_reg(0x00, &reg00);
    reg00 &= 0xBF;
    es8311_write_reg(0x00, reg00);
    
    uint8_t res_val = 0x0C;
    if (bits_per_sample == 24) res_val = 0x00;
    else if (bits_per_sample == 32) res_val = 0x10;
    
    es8311_write_reg(0x09, res_val);
    es8311_write_reg(0x0A, res_val);
    
    es8311_write_reg(0x0D, 0x01);
    vTaskDelay(pdMS_TO_TICKS(10));
    es8311_write_reg(0x0E, 0x02);
    vTaskDelay(pdMS_TO_TICKS(10));
    es8311_write_reg(0x12, 0x00);
    es8311_write_reg(0x13, 0x10);
    es8311_write_reg(0x1C, 0x6A);
    es8311_write_reg(0x37, 0x08);
    
    es8311_write_reg(0x31, (volume_is_muted() && !s_boost) ? 0x60 : 0x00);
    es8311_write_reg(0x32, s_boost ? VOLUME_DAC_REG_MAX : volume_dac_reg());
    s_codec_ready = true;
    
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "[Codec Init] ES8311 hardware pathways configured and unmuted.");
}

void audio_apply_volume(void) {
    if (!s_codec_ready) return;
    es8311_write_reg(0x31, (volume_is_muted() && !s_boost) ? 0x60 : 0x00);
    es8311_write_reg(0x32, s_boost ? VOLUME_DAC_REG_MAX : volume_dac_reg());
}

void audio_boost(bool on) {
    s_boost = on;
    audio_apply_volume();                   // no-op until the codec has been initialised
}

void audio_hw_init(void) {
    if (!s_i2s_mtx) s_i2s_mtx = xSemaphoreCreateMutex();
    init_es8311_device();
}

static esp_err_t i2s_write_locked(const void *data, size_t bytes, size_t *written, uint32_t timeout_ms) {
    size_t dummy = 0;
    if (!written) written = &dummy;
    *written = 0;
    if (s_i2s_mtx) xSemaphoreTake(s_i2s_mtx, portMAX_DELAY);
    esp_err_t err = tx_chan ? i2s_channel_write(tx_chan, data, bytes, written, timeout_ms) : ESP_ERR_INVALID_STATE;
    if (s_i2s_mtx) xSemaphoreGive(s_i2s_mtx);
    return err;
}

static void init_i2s_audio_locked(uint32_t sample_rate, uint16_t num_channels, uint16_t bits_per_sample) {
    ESP_LOGI(TAG, "[I2S Audio] Initializing transceiver channel...");
    if (tx_chan != NULL) {
        ESP_LOGI(TAG, "[I2S Audio] Deleting existing active I2S channel...");
        i2s_channel_disable(tx_chan);
        i2s_del_channel(tx_chan);
        tx_chan = NULL;
    }

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    esp_err_t ch_err = i2s_new_channel(&chan_cfg, &tx_chan, NULL);
    for (int shrink = 0; ch_err != ESP_OK && shrink < 3; shrink++) {
        // The DMA descriptors / buffers come from internal RAM, which is nearly full on the running watch:
        // ask for smaller ones instead of ending up with no audio at all.
        tx_chan = NULL;
        chan_cfg.dma_desc_num  = chan_cfg.dma_desc_num > 3 ? chan_cfg.dma_desc_num - 1 : 2;
        chan_cfg.dma_frame_num = chan_cfg.dma_frame_num > 64 ? chan_cfg.dma_frame_num / 2 : 32;
        ESP_LOGW(TAG, "[I2S Audio] i2s_new_channel failed (%s), retry with %u x %u frames",
                 esp_err_to_name(ch_err), (unsigned)chan_cfg.dma_desc_num, (unsigned)chan_cfg.dma_frame_num);
        ch_err = i2s_new_channel(&chan_cfg, &tx_chan, NULL);
    }
    if (ch_err != ESP_OK) {
        ESP_LOGE(TAG, "[I2S Audio] cannot create the I2S channel: %s", esp_err_to_name(ch_err));
        tx_chan = NULL;
        return;
    }

    i2s_slot_mode_t slot_mode = (num_channels == 2) ? I2S_SLOT_MODE_STEREO : I2S_SLOT_MODE_MONO;
    i2s_data_bit_width_t bits_cfg = I2S_DATA_BIT_WIDTH_16BIT;
    if (bits_per_sample == 24) bits_cfg = I2S_DATA_BIT_WIDTH_24BIT;
    else if (bits_per_sample == 32) bits_cfg = I2S_DATA_BIT_WIDTH_32BIT;

    ESP_LOGI(TAG, "[I2S Audio] Configuring driver GPIOs:\n"
                  "             * MCLK  -> GPIO 16\n"
                  "             * BCLK  -> GPIO 41\n"
                  "             * LRCK  -> GPIO 45\n"
                  "             * DOUT  -> GPIO 40\n"
                  "             * DIN   -> GPIO 42");

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(bits_cfg, slot_mode),
        .gpio_cfg = {
            .mclk = GPIO_NUM_16,
            .bclk = GPIO_NUM_41,
            .ws = GPIO_NUM_45,
            .dout = GPIO_NUM_40, 
            .din = GPIO_NUM_42,  
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    if (i2s_channel_init_std_mode(tx_chan, &std_cfg) != ESP_OK || i2s_channel_enable(tx_chan) != ESP_OK) {
        ESP_LOGE(TAG, "[I2S Audio] cannot start the I2S channel");
        i2s_del_channel(tx_chan);
        tx_chan = NULL;
        return;
    }

    ESP_LOGI(TAG, "[I2S Audio] Enabling hardware PA on GPIO 46...");
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << GPIO_NUM_46),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = 0,
        .pull_up_en = 0
    };
    gpio_config(&io_conf);
    gpio_set_level(GPIO_NUM_46, 1);
}

void init_i2s_audio(uint32_t sample_rate, uint16_t num_channels, uint16_t bits_per_sample) {
    if (s_i2s_mtx) xSemaphoreTake(s_i2s_mtx, portMAX_DELAY);
    init_i2s_audio_locked(sample_rate, num_channels, bits_per_sample);
    if (s_i2s_mtx) xSemaphoreGive(s_i2s_mtx);
}

bool audio_out_open(uint32_t sample_rate, uint16_t channels, uint16_t bits) {
    init_es8311_codec(sample_rate, bits);
    init_i2s_audio(sample_rate, channels, bits);
    return tx_chan != NULL;
}

int audio_out_write(const void *data, size_t bytes) {
    size_t written = 0;
    esp_err_t err = i2s_write_locked(data, bytes, &written, 2000);
    return err == ESP_OK ? (int)written : -1;
}

// Puts the ES8311 into its power-down state (the esp_codec_dev "suspend" sequence). Without it the DAC / analog block stays
// powered for the rest of the session after the first sound (alarm, beep, music), a few mA on a watch that otherwise idles
// at very little. The next audio_out_open() runs the full reset + init sequence again, so nothing else has to change.
static void es8311_standby(void) {
    if (!s_codec_ready) return;
    s_codec_ready = false;
    es8311_write_reg(0x32, 0x00);
    es8311_write_reg(0x17, 0x00);
    es8311_write_reg(0x0E, 0xFF);
    es8311_write_reg(0x12, 0x02);
    es8311_write_reg(0x14, 0x00);
    es8311_write_reg(0x0D, 0xFA);
    es8311_write_reg(0x15, 0x00);
    es8311_write_reg(0x37, 0x08);
    es8311_write_reg(0x02, 0x10);
    es8311_write_reg(0x00, 0x00);
    es8311_write_reg(0x00, 0x1F);
    es8311_write_reg(0x01, 0x30);
    es8311_write_reg(0x01, 0x00);
    es8311_write_reg(0x45, 0x00);
    es8311_write_reg(0x0D, 0xFC);
    es8311_write_reg(0x02, 0x00);
}

void audio_out_release(void) {
    if (s_i2s_mtx) xSemaphoreTake(s_i2s_mtx, portMAX_DELAY);
    gpio_set_level(GPIO_NUM_46, 0);
    if (tx_chan != NULL) {                  // also stops MCLK/BCLK/WS, which kept toggling after playback ended
        i2s_channel_disable(tx_chan);
        i2s_del_channel(tx_chan);
        tx_chan = NULL;
    }
    es8311_standby();
    if (s_i2s_mtx) xSemaphoreGive(s_i2s_mtx);
}

void audio_out_close(void) {
    audio_out_release();
}

void audio_stop_wav(void) {
    if (!wav_playing && wav_task_handle == NULL) return;
    wav_playing = false;
    for (int i = 0; i < 100 && wav_task_handle != NULL; i++) vTaskDelay(pdMS_TO_TICKS(10));
}

bool mount_sd_card(void) {
    return sd_card_mount();
}

static uint16_t rd16le(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wav_task_exit(char *filepath, FILE *f) {
    if (f) fclose(f);
    free(filepath);
    wav_playing = false;
    wav_task_handle = NULL;
}

static void wav_play_task(void *arg) {
    char *filepath = (char *)arg;
    ESP_LOGI(TAG, "[Audio Task] Preparing to play WAV file: %s", filepath);
    FILE *f = fopen(filepath, "rb");
    if (!f) {
        ESP_LOGE(TAG, "[Audio Task] Failed to open audio file: %s", filepath);
        wav_task_exit(filepath, NULL);
        return;
    }

    uint8_t riff[12];
    if (fread(riff, 1, sizeof(riff), f) != sizeof(riff) ||
        memcmp(riff, "RIFF", 4) != 0 || memcmp(riff + 8, "WAVE", 4) != 0) {
        ESP_LOGE(TAG, "[Audio Task] Not a valid WAV file - missing RIFF/WAVE header descriptor.");
        wav_task_exit(filepath, f);
        return;
    }

    uint32_t sample_rate = 0, data_len = 0;
    uint16_t num_channels = 0, bits_per_sample = 0, fmt_tag = 0;
    bool have_fmt = false, have_data = false;
    uint8_t ch[8];
    while (fread(ch, 1, sizeof(ch), f) == sizeof(ch)) {
        uint32_t sz = rd32le(ch + 4);
        if (memcmp(ch, "fmt ", 4) == 0 && sz >= 16) {
            uint8_t fmt[16];
            if (fread(fmt, 1, sizeof(fmt), f) != sizeof(fmt)) break;
            fmt_tag = rd16le(fmt);
            num_channels = rd16le(fmt + 2);
            sample_rate = rd32le(fmt + 4);
            bits_per_sample = rd16le(fmt + 14);
            have_fmt = true;
            uint32_t skip = (sz - 16) + (sz & 1);
            if (skip) fseek(f, (long)skip, SEEK_CUR);
        } else if (memcmp(ch, "data", 4) == 0) {
            data_len = sz;
            have_data = true;
            break;
        } else {
            fseek(f, (long)(sz + (sz & 1)), SEEK_CUR);
        }
    }

    if (!have_fmt || !have_data || (fmt_tag != 1 && fmt_tag != 0xFFFE) ||
        (num_channels != 1 && num_channels != 2) ||
        (bits_per_sample != 16 && bits_per_sample != 24 && bits_per_sample != 32)) {
        ESP_LOGE(TAG, "[Audio Task] Unsupported WAV (fmt=%u ch=%u bits=%u). Need PCM, mono/stereo.",
                 fmt_tag, num_channels, bits_per_sample);
        wav_task_exit(filepath, f);
        return;
    }

    ESP_LOGI(TAG, "[Audio Task] Parsing successful. Rate: %lu Hz, Channels: %u, Bits: %u",
             (unsigned long)sample_rate, num_channels, bits_per_sample);

    init_es8311_codec(sample_rate, bits_per_sample);
    init_i2s_audio(sample_rate, num_channels, bits_per_sample);

    size_t chunk_size = 4096;
    uint8_t *buf = heap_caps_malloc(chunk_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) buf = malloc(chunk_size);
    if (!buf) {
        wav_task_exit(filepath, f);
        return;
    }

    bool unbounded = (data_len == 0 || data_len == 0xFFFFFFFFu);
    uint32_t remaining = data_len;

    ESP_LOGI(TAG, "[Audio Task] Commencing write buffer operations...");
    while (wav_playing && (unbounded || remaining > 0)) {
        size_t want = (!unbounded && remaining < chunk_size) ? remaining : chunk_size;
        size_t bytes_read = fread(buf, 1, want, f);
        if (bytes_read == 0) break;
        size_t bytes_written = 0;
        i2s_write_locked(buf, bytes_read, &bytes_written, 1000);
        if (!unbounded) remaining -= bytes_read;
    }

    free(buf);
    ESP_LOGI(TAG, "[Audio Task] Muting PA amplifier pin GPIO 46 and stopping the I2S clocks.");
    audio_out_release();
    ESP_LOGI(TAG, "[Audio Task] Audio playback completed.");
    wav_task_exit(filepath, f);
}

void play_wav_file(const char *filepath) {
    mp3_player_stop_audio();
    if (wav_playing) {
        ESP_LOGI(TAG, "[Audio Task] Stopping active WAV play task before loading new audio.");
        wav_playing = false;
        vTaskDelay(pdMS_TO_TICKS(150));
    }
    
    char *path_copy = strdup(filepath);
    if (!path_copy) return;
    wav_playing = true;
    if (media_task_run(wav_play_task, path_copy, 5, &wav_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "[Audio Task] cannot start the WAV task (no free media worker)");
        wav_playing = false;                 // otherwise the watch believes a WAV is playing for ever
        wav_task_handle = NULL;
        free(path_copy);
    }
}

static void synth_tone_task(void *arg) {
    test_tone_config_t *config = (test_tone_config_t *)arg;
    ESP_LOGI(TAG, "[Synth Task] Generating test tone: Waveform: %s, Freq: %lu Hz, Rate: %lu Hz, Duration: %lu ms",
                  (config->wave_type == 0) ? "Sine" : "Square",
                  config->frequency, config->sample_rate, config->duration_ms);

    init_es8311_codec(config->sample_rate, 16);
    init_i2s_audio(config->sample_rate, 1, 16);

    uint32_t samples_needed = (config->sample_rate * config->duration_ms) / 1000;
    size_t chunk_size = 512;
    int16_t *buf = malloc(chunk_size * sizeof(int16_t));

    if (buf) {
        double increment = 2.0 * M_PI * config->frequency / config->sample_rate;
        double x = 0;
        uint32_t samples_written = 0;

        while (wav_playing && samples_written < samples_needed) {
            uint32_t to_write = (samples_needed - samples_written > chunk_size) ? chunk_size : (samples_needed - samples_written);
            for (uint32_t i = 0; i < to_write; i++) {
                if (config->wave_type == 0) {
                    buf[i] = (int16_t)(sinf(x) * 16383.0);
                } else {
                    buf[i] = (sinf(x) >= 0) ? 8192 : -8192;
                }
                x += increment;
                if (x >= 2.0 * M_PI) {
                    x -= 2.0 * M_PI;
                }
            }
            size_t bytes_written = 0;
            i2s_write_locked(buf, to_write * sizeof(int16_t), &bytes_written, 1000);
            samples_written += to_write;
        }
        free(buf);
    }

    ESP_LOGI(TAG, "[Synth Task] Synthesized tone generation finished. Muting hardware PA.");
    audio_out_release();
    wav_playing = false;
    free(config);
    wav_task_handle = NULL;
}

void play_synthesized_test_tone(uint8_t wave_type, uint32_t frequency) {
    mp3_player_stop_audio();
    if (wav_playing) {
        ESP_LOGI(TAG, "[Synth Task] Terminating existing audio task before starting test...");
        wav_playing = false;
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    test_tone_config_t *config = malloc(sizeof(test_tone_config_t));
    if (config) {
        config->sample_rate = 16000;
        config->frequency = frequency;
        config->duration_ms = 2000;
        config->wave_type = wave_type;

        wav_playing = true;
        if (media_task_run(synth_tone_task, config, 5, &wav_task_handle) != pdPASS) {
            ESP_LOGE(TAG, "[Synth Task] cannot start the test tone task (no free media worker)");
            wav_playing = false;
            wav_task_handle = NULL;
            free(config);
        }
    }
}

static void close_text_viewer_cb(lv_event_t *e) {
    (void)e;
    if (text_viewer) {
        lv_obj_delete(text_viewer);
        text_viewer = NULL;
    }
}

static void view_text_file(const char *filepath) {
    FILE *f = fopen(filepath, "r");
    if (!f) return;

    char *buf = heap_caps_malloc(4096, MALLOC_CAP_SPIRAM);
    if (!buf) {
        fclose(f);
        return;
    }
    size_t bytes_read = fread(buf, 1, 4095, f);
    buf[bytes_read] = '\0';
    fclose(f);

    text_viewer = lv_obj_create(explorer_container);
    lv_obj_set_size(text_viewer, 410, 502);
    lv_obj_set_style_bg_color(text_viewer, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(text_viewer, LV_OPA_COVER, 0);
    lv_obj_center(text_viewer);
    lv_obj_move_foreground(text_viewer);

    lv_obj_t *ta = lv_textarea_create(text_viewer);
    lv_obj_set_size(ta, 390, 420);
    lv_obj_align(ta, LV_ALIGN_TOP_MID, 0, 10);
    lv_textarea_set_text(ta, buf);
    lv_obj_set_style_text_font(ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(ta, lv_color_black(), 0);
    lv_obj_set_style_text_color(ta, lv_color_white(), 0);

    lv_obj_t *btn_close = lv_button_create(text_viewer);
    lv_obj_set_size(btn_close, 100, 40);
    lv_obj_align(btn_close, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_t *lbl_close = lv_label_create(btn_close);
    lv_label_set_text(lbl_close, "Close");
    lv_obj_center(lbl_close);
    lv_obj_add_event_cb(btn_close, close_text_viewer_cb, LV_EVENT_CLICKED, NULL);

    free(buf);
}

static void close_img_viewer_cb(lv_event_t *e) {
    (void)e;
    mjpeg_playing = false;
    canvas_img = NULL;
    if (img_viewer) {
        lv_obj_delete(img_viewer);
        img_viewer = NULL;
    }
}

static void mjpeg_play_task(void *arg) {
    char *filepath = (char *)arg;
    FILE *f = fopen(filepath, "rb");
    if (!f) {
        free(filepath);
        mjpeg_playing = false;
        mjpeg_task_handle = NULL;
        vTaskDelete(NULL);
        return;
    }

    size_t temp_buf_size = 64 * 1024;
    uint8_t *frame_buf = heap_caps_malloc(temp_buf_size, MALLOC_CAP_SPIRAM);
    uint8_t *work_buf = heap_caps_malloc(3100, MALLOC_CAP_SPIRAM);

    if (frame_buf && work_buf) {
        while (mjpeg_playing) {
            int c;
            while ((c = fgetc(f)) != EOF) {
                if (c == 0xFF) {
                    int next = fgetc(f);
                    if (next == 0xD8) {
                        break;
                    }
                }
            }
            if (feof(f)) {
                fseek(f, 0, SEEK_SET);
                continue;
            }

            uint32_t frame_len = 2;
            frame_buf[0] = 0xFF;
            frame_buf[1] = 0xD8;

            bool found_eoi = false;
            while (frame_len < temp_buf_size - 1 && mjpeg_playing) {
                int byte = fgetc(f);
                if (byte == EOF) break;
                frame_buf[frame_len++] = byte;
                if (byte == 0xD9 && frame_buf[frame_len - 2] == 0xFF) {
                    found_eoi = true;
                    break;
                }
            }

            if (found_eoi && mjpeg_playing && canvas_img != NULL) {
                JDEC jd;
                jpeg_decode_t dec = {
                    .data = frame_buf,
                    .len = frame_len,
                    .offset = 0,
                    .out_buf = (uint16_t *)mjpeg_canvas_buf,
                    .out_width = CAM_WIDTH,
                    .out_height = CAM_HEIGHT,
                    .x_off = 0,
                    .y_off = 0
                };

                if (jd_prepare(&jd, jpg_input_func, work_buf, 3100, &dec) == JDR_OK) {
                    jd_decomp(&jd, jpg_output_func, 0);
                    if (mjpeg_playing && canvas_img != NULL) {
                        if (bsp_display_lock(10)) {
                            if (canvas_img != NULL) lv_obj_invalidate(canvas_img);
                            bsp_display_unlock();
                        }
                    }
                }
                vTaskDelay(pdMS_TO_TICKS(50));
            } else {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
    }

    free(frame_buf);
    free(work_buf);
    fclose(f);
    free(filepath);
    
    vTaskDelay(pdMS_TO_TICKS(150));
    if (mjpeg_canvas_buf) {
        free(mjpeg_canvas_buf);
        mjpeg_canvas_buf = NULL;
    }
    
    mjpeg_playing = false;
    mjpeg_task_handle = NULL;
    vTaskDelete(NULL);
}

// Superseded by video_player.c (kept for reference, no longer called)
__attribute__((unused)) static void view_mjpeg_file(const char *filepath) {
    if (mjpeg_playing || wav_playing) {
        stop_file_explorer_media();
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    img_viewer = lv_obj_create(explorer_container);
    lv_obj_set_size(img_viewer, 410, 502);
    lv_obj_set_style_bg_color(img_viewer, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(img_viewer, LV_OPA_COVER, 0);
    lv_obj_center(img_viewer);
    lv_obj_move_foreground(img_viewer);

    canvas_img = lv_canvas_create(img_viewer);
    mjpeg_canvas_buf = heap_caps_malloc(CAM_WIDTH * CAM_HEIGHT * 2, MALLOC_CAP_SPIRAM);
    if (!mjpeg_canvas_buf) {
        lv_obj_delete(img_viewer);
        img_viewer = NULL;
        canvas_img = NULL;
        return;
    }
    memset(mjpeg_canvas_buf, 0, CAM_WIDTH * CAM_HEIGHT * 2);
    lv_canvas_set_buffer(canvas_img, mjpeg_canvas_buf, CAM_WIDTH, CAM_HEIGHT, LV_COLOR_FORMAT_RGB565);
    
    lv_obj_center(canvas_img);

    lv_obj_t *btn_close = lv_button_create(img_viewer);
    lv_obj_set_size(btn_close, 100, 40);
    lv_obj_align(btn_close, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_t *lbl_close = lv_label_create(btn_close);
    lv_label_set_text(lbl_close, "Close");
    lv_obj_center(lbl_close);
    lv_obj_add_event_cb(btn_close, close_img_viewer_cb, LV_EVENT_CLICKED, NULL);

    char *path_copy = strdup(filepath);
    mjpeg_playing = true;
    xTaskCreate(mjpeg_play_task, "mjpeg_play", 8192, path_copy, 5, &mjpeg_task_handle);
}

static void explorer_open_file(const char *path) {
    vlog_trace(TAG, "open_file: %s", path);
    const char *slash = strrchr(path, '/');
    const char *ext = strrchr(path, '.');
    if (!ext || (slash && ext < slash)) return;

    if (strcasecmp(ext, ".c") == 0 || strcasecmp(ext, ".txt") == 0) {
        view_text_file(path);
    } else if (strcasecmp(ext, ".wav") == 0) {
        play_wav_file(path);
    } else if (strcasecmp(ext, ".mp3") == 0) {
        mp3_player_open(explorer_container, path);
    } else if (video_player_supports(path)) {            // .mjpeg / .mjpg / .mjp and raw .bin / .rgb565
        video_player_open(explorer_container, path);
    } else if (strcasecmp(ext, ".jpg") == 0 || strcasecmp(ext, ".jpeg") == 0 ||
               strcasecmp(ext, ".png") == 0) {
        image_viewer_open(explorer_container, path);
    }
}

static void explorer_test_tone(int kind) {
    if (kind == 0) play_synthesized_test_tone(0, 1000);
    else           play_synthesized_test_tone(1, 440);
}

static const file_browser_ops_t s_browser_ops = {
    .open_file = explorer_open_file,
    .test_tone = explorer_test_tone,
};

void start_file_explorer(void) {
    vlog_trace(TAG, "start_file_explorer");
    if (!mount_sd_card()) {
        ESP_LOGE(TAG, "Could not launch File Explorer - No SD Card found.");
        return;
    }

    if (explorer_container == NULL) {
        explorer_container = lv_obj_create(tile_tools);
        lv_obj_remove_style_all(explorer_container);
        lv_obj_set_size(explorer_container, 410, 502);
        lv_obj_set_style_bg_color(explorer_container, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(explorer_container, LV_OPA_COVER, 0);

        file_list = lv_list_create(explorer_container);
        lv_obj_set_size(file_list, 390, 440);
        lv_obj_align(file_list, LV_ALIGN_TOP_MID, 0, 10);
        lv_obj_set_style_bg_color(file_list, lv_color_black(), 0);
        lv_obj_set_style_text_color(file_list, lv_color_white(), 0);

        file_browser_attach(file_list, &s_browser_ops);
        file_browser_show();
    } else {
        lv_obj_remove_flag(explorer_container, LV_OBJ_FLAG_HIDDEN);
        file_browser_show();
    }
}

void close_file_explorer(void) {
    vlog_trace(TAG, "close_file_explorer");
    mp3_player_close();
    image_viewer_close();
    video_player_close();
    stop_file_explorer_media();
    if (explorer_container != NULL) {
        lv_obj_add_flag(explorer_container, LV_OBJ_FLAG_HIDDEN);
    }
}

void stop_file_explorer_media(void) {
    if (wav_playing) {
        wav_playing = false;
    }
    if (mjpeg_playing) {
        mjpeg_playing = false;
    }
}

bool file_explorer_media_active(void) {
    return wav_playing || mjpeg_playing || video_player_is_playing();
}

bool file_explorer_back(void) {
    vlog_trace(TAG, "back: text %d, video %d, mp3 %d, image %d", (int)(text_viewer != NULL), (int)(img_viewer != NULL),
               (int)mp3_player_is_open(), (int)image_viewer_is_open());
    if (text_viewer) { close_text_viewer_cb(NULL); return true; }
    if (img_viewer)  { close_img_viewer_cb(NULL);  return true; }
    if (video_player_is_open()) { video_player_close(); return true; }
    if (mp3_player_is_open())   { mp3_player_close();   return true; }
    if (image_viewer_is_open()) { image_viewer_close(); return true; }
    return file_browser_back();
}
