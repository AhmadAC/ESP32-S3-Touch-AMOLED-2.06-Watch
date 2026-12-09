// File: Smartwatch_OS/main/qmi8658.c
#include "qmi8658.h"
#include "driver/i2c_master.h"
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "QMI8658";

#define REG_WHO_AM_I 0x00   // reads 0x05
#define REG_CTRL1    0x02
#define REG_CTRL2    0x03   // accel: [6:4] full scale, [3:0] ODR
#define REG_CTRL3    0x04   // gyro:  [6:4] full scale, [3:0] ODR
#define REG_CTRL5    0x06   // low-pass filters
#define REG_CTRL7    0x08   // enable accel / gyro
#define REG_AX_L     0x35
#define REG_RESET    0x60

#define ACC_LSB_PER_G    8192.0f   // +-4 g
#define GYR_LSB_PER_DPS  64.0f     // +-512 dps

static i2c_master_dev_handle_t s_dev = NULL;
static i2c_master_bus_handle_t s_bus = NULL;

static bool wr(uint8_t reg, uint8_t val) {
    uint8_t b[2] = { reg, val };
    return i2c_master_transmit(s_dev, b, 2, 100) == ESP_OK;
}

static bool rd(uint8_t reg, uint8_t *out, size_t n) {
    return i2c_master_transmit_receive(s_dev, &reg, 1, out, n, 100) == ESP_OK;
}

bool qmi8658_init(void) {
    if (s_dev) return true;
    s_bus = bsp_i2c_get_handle();
    if (!s_bus) { bsp_i2c_init(); s_bus = bsp_i2c_get_handle(); }
    if (!s_bus) { ESP_LOGE(TAG, "no I2C bus"); return false; }

    static const uint8_t addrs[] = { 0x6B, 0x6A };
    for (size_t i = 0; i < sizeof(addrs); i++) {
        i2c_device_config_t dc = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addrs[i],
            .scl_speed_hz = 400000,
        };
        if (i2c_master_bus_add_device(s_bus, &dc, &s_dev) != ESP_OK) { s_dev = NULL; continue; }
        uint8_t id = 0;
        if (rd(REG_WHO_AM_I, &id, 1) && id == 0x05) { ESP_LOGI(TAG, "found at 0x%02X", addrs[i]); break; }
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
    if (!s_dev) { ESP_LOGE(TAG, "QMI8658 not found on the I2C bus"); return false; }

    wr(REG_RESET, 0xB0);                  // soft reset
    vTaskDelay(pdMS_TO_TICKS(20));
    bool ok = wr(REG_CTRL1, 0x40);        // register address auto-increment
    ok &= wr(REG_CTRL7, 0x00);
    ok &= wr(REG_CTRL2, 0x15);            // accel +-4 g, 250 Hz
    ok &= wr(REG_CTRL3, 0x55);            // gyro +-512 dps, 250 Hz
    ok &= wr(REG_CTRL5, 0x11);            // accel + gyro low-pass on
    ok &= wr(REG_CTRL7, 0x03);            // accel + gyro enabled
    vTaskDelay(pdMS_TO_TICKS(30));
    if (!ok) { ESP_LOGE(TAG, "configuration failed"); qmi8658_deinit(); return false; }
    return true;
}

bool qmi8658_read(float acc_g[3], float gyr_dps[3]) {
    if (!s_dev) return false;
    uint8_t b[12];
    if (!rd(REG_AX_L, b, sizeof(b))) return false;
    int16_t v[6];
    for (int i = 0; i < 6; i++) v[i] = (int16_t)((uint16_t)b[2 * i] | ((uint16_t)b[2 * i + 1] << 8));
    for (int i = 0; i < 3; i++) {
        acc_g[i]   = (float)v[i] / ACC_LSB_PER_G;
        gyr_dps[i] = (float)v[3 + i] / GYR_LSB_PER_DPS;
    }
    return true;
}

void qmi8658_deinit(void) {
    if (!s_dev) return;
    wr(REG_CTRL7, 0x00);                  // sensors off (saves power)
    i2c_master_bus_rm_device(s_dev);
    s_dev = NULL;
}
