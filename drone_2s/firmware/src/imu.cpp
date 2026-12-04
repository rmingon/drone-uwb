#include "imu.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "i2c_bus.h"
#include "pins.h"

static const char *TAG = "imu";

static const uint32_t I2C_HZ = 400000;
static const int I2C_TIMEOUT_MS = 20;
static const uint8_t REG_CONFIG = 0x1A;
static const uint8_t REG_GYRO_CONFIG = 0x1B;
static const uint8_t REG_ACCEL_CONFIG = 0x1C;
static const uint8_t REG_ACCEL_XOUT_H = 0x3B;
static const uint8_t REG_PWR_MGMT_1 = 0x6B;
static const uint8_t REG_WHO_AM_I = 0x75;
static const uint8_t WHO_AM_I_MPU6050 = 0x68;
static const uint8_t PWR_RESET = 0x80;
static const uint8_t PWR_CLOCK_GYRO_X = 0x01;
static const uint8_t DLPF_44HZ = 0x03;
static const uint8_t GYRO_1000DPS = 0x10;
static const uint8_t ACCEL_8G = 0x10;
static const float GYRO_LSB_PER_DPS = 32.8f;
static const float ACCEL_LSB_PER_G = 4096.0f;
static const int INIT_ATTEMPTS = 5;

static i2c_master_dev_handle_t s_device;
static bool s_ready;

static bool write_register(uint8_t reg, uint8_t value) {
    const uint8_t frame[2] = {reg, value};
    return i2c_master_transmit(s_device, frame, sizeof(frame), I2C_TIMEOUT_MS) == ESP_OK;
}

static bool read_registers(uint8_t reg, uint8_t *data, size_t length) {
    return i2c_master_transmit_receive(s_device, &reg, 1, data, length, I2C_TIMEOUT_MS) == ESP_OK;
}

static bool init_once(void) {
    if (i2c_master_probe(i2c_bus(), I2C_ADDR_MPU6050, I2C_TIMEOUT_MS) != ESP_OK) {
        ESP_LOGE(TAG, "no MPU-6050 at 0x%02x", I2C_ADDR_MPU6050);
        return false;
    }
    if (s_device == nullptr) {
        i2c_device_config_t device = {};
        device.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        device.device_address = I2C_ADDR_MPU6050;
        device.scl_speed_hz = I2C_HZ;
        if (i2c_master_bus_add_device(i2c_bus(), &device, &s_device) != ESP_OK) {
            s_device = nullptr;
            return false;
        }
    }

    uint8_t id = 0;
    if (!read_registers(REG_WHO_AM_I, &id, 1)) {
        ESP_LOGE(TAG, "WHO_AM_I read failed");
        return false;
    }
    if (id != WHO_AM_I_MPU6050) {
        ESP_LOGW(TAG, "WHO_AM_I 0x%02x, a genuine MPU-6050 answers 0x68", id);
    }

    write_register(REG_PWR_MGMT_1, PWR_RESET);
    vTaskDelay(pdMS_TO_TICKS(100));
    if (!write_register(REG_PWR_MGMT_1, PWR_CLOCK_GYRO_X) || !write_register(REG_CONFIG, DLPF_44HZ) ||
        !write_register(REG_GYRO_CONFIG, GYRO_1000DPS) || !write_register(REG_ACCEL_CONFIG, ACCEL_8G)) {
        ESP_LOGE(TAG, "configuration writes not acknowledged");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    s_ready = true;
    ESP_LOGI(TAG, "MPU-6050 ready: 44 Hz low-pass, +-1000 deg/s, +-8 g");
    return true;
}

bool imu_init(void) {
    if (s_ready) {
        return true;
    }
    for (int attempt = 1; attempt <= INIT_ATTEMPTS; attempt++) {
        if (init_once()) {
            return true;
        }
        ESP_LOGW(TAG, "start-up attempt %d of %d failed", attempt, INIT_ATTEMPTS);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return false;
}

bool imu_ready(void) {
    return s_ready;
}

bool imu_read(float gyro_dps[3], float accel_g[3]) {
    if (!s_ready) {
        return false;
    }
    uint8_t raw[14];
    if (!read_registers(REG_ACCEL_XOUT_H, raw, sizeof(raw))) {
        return false;
    }
    for (int axis = 0; axis < 3; axis++) {
        accel_g[axis] = (int16_t)(raw[2 * axis] << 8 | raw[2 * axis + 1]) / ACCEL_LSB_PER_G;
        gyro_dps[axis] = (int16_t)(raw[8 + 2 * axis] << 8 | raw[9 + 2 * axis]) / GYRO_LSB_PER_DPS;
    }
    return true;
}
