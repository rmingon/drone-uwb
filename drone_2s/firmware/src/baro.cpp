#include "baro.h"

#include <atomic>
#include <math.h>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "i2c_bus.h"
#include "pins.h"

static const char *TAG = "baro";

static const uint32_t I2C_HZ = 400000;
static const int I2C_TIMEOUT_MS = 50;
static const uint8_t CHIP_ID_BMP280 = 0x58;
static const uint8_t CHIP_ID_BME280 = 0x60;
static const uint8_t REG_CALIBRATION = 0x88;
static const uint8_t REG_CHIP_ID = 0xD0;
static const uint8_t REG_RESET = 0xE0;
static const uint8_t REG_CTRL_MEAS = 0xF4;
static const uint8_t REG_CONFIG = 0xF5;
static const uint8_t REG_PRESSURE = 0xF7;
static const uint8_t RESET_COMMAND = 0xB6;
static const uint8_t CTRL_MEAS_T2_P16_NORMAL = 0x57;
static const uint8_t CONFIG_STANDBY_0_5_MS_FILTER_16 = 0x10;
static const uint32_t RESET_SETTLE_MS = 10;
static const uint32_t SAMPLE_PERIOD_MS = 40;
static const uint32_t SETTLE_SAMPLES = 25;
static const uint32_t GROUND_SAMPLES = 50;
static const uint32_t MAX_FAILED_READS = 10;
static const uint32_t RETRY_MS = 2000;
static const double PRESSURE_EXPONENT = 0.190295;
static const double PRESSURE_SCALE_M = 44330.0;
static const uint32_t TASK_STACK_BYTES = 4096;
static const UBaseType_t TASK_PRIORITY = 3;
static const BaseType_t TASK_CORE = 1;

struct Calibration {
    uint16_t t1;
    int16_t t2;
    int16_t t3;
    uint16_t p1;
    int16_t p2;
    int16_t p3;
    int16_t p4;
    int16_t p5;
    int16_t p6;
    int16_t p7;
    int16_t p8;
    int16_t p9;
};

static i2c_master_dev_handle_t s_device;
static Calibration s_calibration;
static std::atomic<bool> s_ready{false};
static std::atomic<float> s_altitude_m{0.0f};
static std::atomic<float> s_pressure_pa{0.0f};
static std::atomic<float> s_temperature_c{0.0f};

static bool read_registers(uint8_t reg, uint8_t *data, size_t length) {
    return i2c_master_transmit_receive(s_device, &reg, 1, data, length, I2C_TIMEOUT_MS) == ESP_OK;
}

static bool write_register(uint8_t reg, uint8_t value) {
    const uint8_t frame[2] = {reg, value};
    return i2c_master_transmit(s_device, frame, sizeof(frame), I2C_TIMEOUT_MS) == ESP_OK;
}

static bool attach(uint8_t address) {
    if (i2c_master_probe(i2c_bus(), address, I2C_TIMEOUT_MS) != ESP_OK) {
        return false;
    }
    i2c_device_config_t device = {};
    device.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device.device_address = address;
    device.scl_speed_hz = I2C_HZ;
    return i2c_master_bus_add_device(i2c_bus(), &device, &s_device) == ESP_OK;
}

static void detach(void) {
    if (s_device != nullptr) {
        i2c_master_bus_rm_device(s_device);
        s_device = nullptr;
    }
}

static bool sensor_begin(void) {
    detach();
    uint8_t address = I2C_ADDR_BMP280;
    if (!attach(address)) {
        address = I2C_ADDR_BMP280 ^ 0x01;
        if (!attach(address)) {
            ESP_LOGE(TAG, "no BMP280 at 0x%02x or 0x%02x", I2C_ADDR_BMP280, address);
            return false;
        }
        ESP_LOGW(TAG, "BMP280 answers at 0x%02x instead of 0x%02x", address, I2C_ADDR_BMP280);
    }

    uint8_t chip_id = 0;
    if (!read_registers(REG_CHIP_ID, &chip_id, 1) || (chip_id != CHIP_ID_BMP280 && chip_id != CHIP_ID_BME280)) {
        ESP_LOGE(TAG, "unexpected chip id 0x%02x", chip_id);
        return false;
    }

    if (!write_register(REG_RESET, RESET_COMMAND)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(RESET_SETTLE_MS));

    uint8_t raw[24];
    if (!read_registers(REG_CALIBRATION, raw, sizeof(raw))) {
        return false;
    }
    uint16_t words[12];
    for (int i = 0; i < 12; i++) {
        words[i] = (uint16_t)(raw[2 * i] | (raw[2 * i + 1] << 8));
    }
    s_calibration.t1 = words[0];
    s_calibration.t2 = (int16_t)words[1];
    s_calibration.t3 = (int16_t)words[2];
    s_calibration.p1 = words[3];
    s_calibration.p2 = (int16_t)words[4];
    s_calibration.p3 = (int16_t)words[5];
    s_calibration.p4 = (int16_t)words[6];
    s_calibration.p5 = (int16_t)words[7];
    s_calibration.p6 = (int16_t)words[8];
    s_calibration.p7 = (int16_t)words[9];
    s_calibration.p8 = (int16_t)words[10];
    s_calibration.p9 = (int16_t)words[11];

    if (!write_register(REG_CONFIG, CONFIG_STANDBY_0_5_MS_FILTER_16) ||
        !write_register(REG_CTRL_MEAS, CTRL_MEAS_T2_P16_NORMAL)) {
        return false;
    }

    ESP_LOGI(TAG, "BMP280 at 0x%02x, chip id 0x%02x", address, chip_id);
    return true;
}

static bool sensor_read(double *pascals, double *celsius) {
    uint8_t raw[6];
    if (!read_registers(REG_PRESSURE, raw, sizeof(raw))) {
        return false;
    }
    const int32_t adc_p = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);
    const int32_t adc_t = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);
    const Calibration &c = s_calibration;

    double var1 = (adc_t / 16384.0 - c.t1 / 1024.0) * c.t2;
    double var2 = (adc_t / 131072.0 - c.t1 / 8192.0) * (adc_t / 131072.0 - c.t1 / 8192.0) * c.t3;
    const double t_fine = var1 + var2;
    *celsius = t_fine / 5120.0;

    var1 = t_fine / 2.0 - 64000.0;
    var2 = var1 * var1 * c.p6 / 32768.0;
    var2 = var2 + var1 * c.p5 * 2.0;
    var2 = var2 / 4.0 + c.p4 * 65536.0;
    var1 = (c.p3 * var1 * var1 / 524288.0 + c.p2 * var1) / 524288.0;
    var1 = (1.0 + var1 / 32768.0) * c.p1;
    if (var1 == 0.0) {
        return false;
    }
    double p = 1048576.0 - adc_p;
    p = (p - var2 / 4096.0) * 6250.0 / var1;
    var1 = c.p9 * p * p / 2147483648.0;
    var2 = p * c.p8 / 32768.0;
    *pascals = p + (var1 + var2 + c.p7) / 16.0;
    return true;
}

static void baro_task(void *arg) {
    for (;;) {
        s_ready = false;
        if (!sensor_begin()) {
            vTaskDelay(pdMS_TO_TICKS(RETRY_MS));
            continue;
        }

        uint32_t samples = 0;
        uint32_t failed = 0;
        double ground_sum = 0.0;
        double ground_pa = 0.0;
        TickType_t wake = xTaskGetTickCount();

        while (failed < MAX_FAILED_READS) {
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

            double pascals = 0.0;
            double celsius = 0.0;
            if (!sensor_read(&pascals, &celsius)) {
                failed++;
                continue;
            }
            failed = 0;
            s_pressure_pa = (float)pascals;
            s_temperature_c = (float)celsius;

            if (samples < SETTLE_SAMPLES + GROUND_SAMPLES) {
                if (samples >= SETTLE_SAMPLES) {
                    ground_sum += pascals;
                }
                samples++;
                if (samples == SETTLE_SAMPLES + GROUND_SAMPLES) {
                    ground_pa = ground_sum / GROUND_SAMPLES;
                    ESP_LOGI(TAG, "ground reference %.1f Pa at %.1f C", ground_pa, celsius);
                }
                continue;
            }

            s_altitude_m = (float)(PRESSURE_SCALE_M * (1.0 - pow(pascals / ground_pa, PRESSURE_EXPONENT)));
            s_ready = true;
        }

        ESP_LOGW(TAG, "sensor stopped answering, starting over");
    }
}

void baro_start(void) {
    i2c_bus();
    xTaskCreatePinnedToCore(baro_task, "baro", TASK_STACK_BYTES, nullptr, TASK_PRIORITY, nullptr, TASK_CORE);
}

bool baro_ready(void) {
    return s_ready;
}

float baro_altitude_m(void) {
    return s_altitude_m;
}

float baro_pressure_pa(void) {
    return s_pressure_pa;
}

float baro_temperature_c(void) {
    return s_temperature_c;
}
