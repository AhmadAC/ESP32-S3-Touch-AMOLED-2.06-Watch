// File: Smartwatch_OS/main/sd_card.c
#include "sd_card.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"
#include "driver/sdmmc_host.h"
#include "driver/spi_common.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "SD_CARD";

// Board wiring (ESP32-S3-Touch-AMOLED-2.06 schematic): the same three GPIOs are
// MOSI/MISO/SCK in SPI mode and CMD/D0/CLK in SDMMC mode; SDCS (GPIO17) is DAT3.
#define SD_PIN_CMD_MOSI  GPIO_NUM_1
#define SD_PIN_CLK_SCK   GPIO_NUM_2
#define SD_PIN_D0_MISO   GPIO_NUM_3
#define SD_PIN_CS        GPIO_NUM_17

// Speed: SDMMC 1-bit at 40 MHz is roughly 3-5x faster than SPI mode at 20 MHz, and video playback (.bin) is limited
// by exactly this. SDMMC is tried first; SPI stays as the fallback so a card / board that refuses it still mounts.
#ifndef SD_PREFER_SDMMC
#define SD_PREFER_SDMMC     1        // 0 = old behaviour (SPI first)
#endif
#ifndef SD_SDMMC_FREQ_KHZ
#define SD_SDMMC_FREQ_KHZ   SDMMC_FREQ_HIGHSPEED   // 40000; falls back to SDMMC_FREQ_DEFAULT (20000) by itself
#endif
#ifndef SD_SPI_FREQ_KHZ
#define SD_SPI_FREQ_KHZ     SDMMC_FREQ_DEFAULT     // 20000; 26700 is worth a try if you stay on SPI
#endif

static sdmmc_card_t *s_card = NULL;

static bool mount_spi(esp_vfs_fat_sdmmc_mount_config_t *mount_config) {
    ESP_LOGI(TAG, "Trying SPI mode (MOSI %d, MISO %d, SCK %d, CS %d)",
             SD_PIN_CMD_MOSI, SD_PIN_D0_MISO, SD_PIN_CLK_SCK, SD_PIN_CS);

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI3_HOST;
    host.max_freq_khz = SD_SPI_FREQ_KHZ;

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = SD_PIN_CMD_MOSI,
        .miso_io_num = SD_PIN_D0_MISO,
        .sclk_io_num = SD_PIN_CLK_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };

    esp_err_t ret = spi_bus_initialize(host.slot, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(ret));
        return false;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = SD_PIN_CS;
    slot_config.host_id = host.slot;

    ret = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_config, mount_config, &s_card);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "SPI mount failed: %s", esp_err_to_name(ret));
        spi_bus_free(host.slot);
        s_card = NULL;
        return false;
    }
    return true;
}

static bool mount_sdmmc_1bit(esp_vfs_fat_sdmmc_mount_config_t *mount_config, int freq_khz) {
    ESP_LOGI(TAG, "Trying SDMMC 1-bit mode at %d kHz (CMD %d, CLK %d, D0 %d)",
             freq_khz, SD_PIN_CMD_MOSI, SD_PIN_CLK_SCK, SD_PIN_D0_MISO);

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.flags = SDMMC_HOST_FLAG_1BIT;
    host.max_freq_khz = freq_khz;

    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.width = 1;
    slot_config.clk = SD_PIN_CLK_SCK;
    slot_config.cmd = SD_PIN_CMD_MOSI;
    slot_config.d0  = SD_PIN_D0_MISO;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    esp_err_t ret = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot_config, mount_config, &s_card);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "SDMMC mount failed: %s", esp_err_to_name(ret));
        s_card = NULL;
        return false;
    }
    return true;
}

bool sd_card_mount(void) {
    if (s_card != NULL) return true;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };

    bool ok;
#if SD_PREFER_SDMMC
    ok = mount_sdmmc_1bit(&mount_config, SD_SDMMC_FREQ_KHZ) ||
         (SD_SDMMC_FREQ_KHZ > SDMMC_FREQ_DEFAULT && mount_sdmmc_1bit(&mount_config, SDMMC_FREQ_DEFAULT)) ||
         mount_spi(&mount_config);
#else
    ok = mount_spi(&mount_config) || mount_sdmmc_1bit(&mount_config, SDMMC_FREQ_DEFAULT);
#endif
    if (ok) {
        ESP_LOGI(TAG, "SD card mounted on %s", SD_MOUNT_POINT);
        sdmmc_card_print_info(stdout, s_card);
        return true;
    }

    ESP_LOGE(TAG, "No usable SD card (not inserted, not FAT/FAT32, or not responding)");
    return false;
}

bool sd_card_is_mounted(void) {
    return s_card != NULL;
}
