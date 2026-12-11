// File: Smartwatch_OS/main/sd_card.c
#include "sd_card.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"
#include "driver/sdmmc_host.h"
#include "driver/spi_common.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "diskio_impl.h"
#include "diskio_sdmmc.h"
#include "ff.h"
#include "tinyusb.h"
#include "tusb_msc_storage.h"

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

// USB mass storage (esp_tinyusb). Speed notes: the card runs SDMMC 1-bit at 40 MHz (about 5 MB/s raw) while the S3's
// USB is Full Speed (12 Mbit/s, about 1 MB/s in practice), so USB is the limit. CONFIG_TINYUSB_MSC_BUFSIZE=4096
// (sdkconfig.defaults) lets every USB transfer move 8 sectors with one SD command instead of one.
// The USB_DRIVE_UNINSTALL_ON_EXIT option below is off on purpose: esp_tinyusb 1.7 cannot reliably be removed again.
#ifndef USB_DRIVE_UNINSTALL_ON_EXIT
#define USB_DRIVE_UNINSTALL_ON_EXIT 0
#endif
static bool s_usb_active = false;     // the PC owns the card right now
static bool s_usb_adopted = false;    // the card has been handed to esp_tinyusb's storage layer (done once)
static bool s_usb_driver = false;     // the TinyUSB device stack is running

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
    if (s_usb_active) return false;          // the PC has the card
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
    return s_card != NULL && !s_usb_active;
}

// ---------------------------------------------------------------------------------------------------------------
// USB mass-storage hand-over
// ---------------------------------------------------------------------------------------------------------------

// One-time: move ownership of the (already initialised) card from this file's own FatFs mount to esp_tinyusb's
// storage layer. From then on the two sides only toggle tinyusb_msc_storage_mount() / _unmount():
//   mounted   = the watch uses /sdcard (the USB host sees "no medium")
//   unmounted = the USB host uses the card
// The card / SDMMC host stay initialised the whole time, only the FatFs registration moves.
static bool usb_adopt_card(void) {
    if (s_usb_adopted) return true;
    if (s_card == NULL) return false;

    // 1. Give the storage layer the card. This does not touch the filesystem yet, so a failure changes nothing.
    tinyusb_msc_sdmmc_config_t cfg = {
        .card = s_card,
        .mount_config = {
            .format_if_mount_failed = false,
            .max_files = 5,
            .allocation_unit_size = 16 * 1024,
        },
    };
    esp_err_t err = tinyusb_msc_storage_init_sdmmc(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_msc_storage_init_sdmmc failed: %s", esp_err_to_name(err));
        return false;
    }

    // 2. Detach our own FatFs mount, the same steps esp_vfs_fat_sdcard_unmount() does, minus the host de-init
    //    and the free() of the card.
    BYTE pdrv = ff_diskio_get_pdrv_card(s_card);
    if (pdrv == 0xFF) {
        ESP_LOGE(TAG, "card has no FatFs drive number");
        tinyusb_msc_storage_deinit();
        return false;
    }
    char drv[3] = { (char)('0' + pdrv), ':', 0 };
    f_mount(NULL, drv, 0);
    ff_diskio_unregister(pdrv);
    esp_vfs_fat_unregister_path(SD_MOUNT_POINT);

    // 3. Mount it again, now through the storage layer, so both sides agree on who has the card.
    err = tinyusb_msc_storage_mount(SD_MOUNT_POINT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "re-mount through the storage layer failed: %s (reboot the watch to get /sdcard back)",
                 esp_err_to_name(err));
        return false;
    }
    s_usb_adopted = true;
    return true;
}

bool sd_card_usb_active(void) { return s_usb_active; }

bool sd_card_usb_acquire(void) {
    if (s_usb_active) return true;
    if (!sd_card_mount()) return false;                    // also mounts the card if nobody has yet
    if (!usb_adopt_card()) return false;

    // watch -> PC. After this /sdcard is gone for the watch.
    esp_err_t err = tinyusb_msc_storage_unmount();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_msc_storage_unmount failed: %s", esp_err_to_name(err));
        return false;
    }

    if (!s_usb_driver) {
        tinyusb_config_t tusb_cfg = {0};                   // default descriptors (Kconfig strings), internal PHY
        err = tinyusb_driver_install(&tusb_cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "tinyusb_driver_install failed: %s", esp_err_to_name(err));
            tinyusb_msc_storage_mount(SD_MOUNT_POINT);     // give the card back to the watch
            return false;
        }
        s_usb_driver = true;
    }

    s_usb_active = true;
    ESP_LOGI(TAG, "SD card handed to the USB host");
    return true;
}

bool sd_card_usb_release(void) {
    if (!s_usb_active) return true;

    // PC -> watch. The host now sees "medium not present" and the watch has /sdcard again.
    esp_err_t err = tinyusb_msc_storage_mount(SD_MOUNT_POINT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_msc_storage_mount failed: %s", esp_err_to_name(err));
        return false;
    }
    s_usb_active = false;

#if USB_DRIVE_UNINSTALL_ON_EXIT
    // Optional: also remove the USB device so the PC drops it completely. Only if the installed esp_tinyusb
    // implements it (the weak reference is NULL when the library does not provide the function).
    extern esp_err_t tinyusb_driver_uninstall(void) __attribute__((weak));
    if (s_usb_driver && tinyusb_driver_uninstall && tinyusb_driver_uninstall() == ESP_OK) s_usb_driver = false;
#endif
    ESP_LOGI(TAG, "SD card back on %s", SD_MOUNT_POINT);
    return true;
}
