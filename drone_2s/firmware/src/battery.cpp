#include "battery.h"

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "pins.h"

static const int SAMPLE_COUNT = 16;
static const int FAST_SAMPLE_COUNT = 4;
static const adc_atten_t ATTENUATION = ADC_ATTEN_DB_12;

static adc_oneshot_unit_handle_t s_unit;
static adc_cali_handle_t s_calibration;
static adc_channel_t s_channel;
static SemaphoreHandle_t s_lock;

void battery_init(void) {
    s_lock = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_lock != nullptr ? ESP_OK : ESP_ERR_NO_MEM);

    adc_unit_t unit_id;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(PIN_BAT_LEVEL, &unit_id, &s_channel));

    adc_oneshot_unit_init_cfg_t unit = {};
    unit.unit_id = unit_id;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &s_unit));

    adc_oneshot_chan_cfg_t channel = {};
    channel.atten = ATTENUATION;
    channel.bitwidth = ADC_BITWIDTH_DEFAULT;
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_unit, s_channel, &channel));

    adc_cali_line_fitting_config_t calibration = {};
    calibration.unit_id = unit_id;
    calibration.atten = ATTENUATION;
    calibration.bitwidth = ADC_BITWIDTH_DEFAULT;
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&calibration, &s_calibration));
}

float battery_read_volts(void) {
    int sum_mv = 0;
    int samples = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < SAMPLE_COUNT; i++) {
        int mv = 0;
        if (adc_oneshot_get_calibrated_result(s_unit, s_calibration, s_channel, &mv) == ESP_OK) {
            sum_mv += mv;
            samples++;
        }
    }
    xSemaphoreGive(s_lock);
    if (samples == 0) {
        return 0.0f;
    }
    const float pin_volts = (float)sum_mv / samples / 1000.0f;
    return pin_volts * (BAT_DIVIDER_TOP_OHMS + BAT_DIVIDER_BOTTOM_OHMS) / BAT_DIVIDER_BOTTOM_OHMS * BAT_CALIBRATION;
}

float battery_read_volts_fast(void) {
    int sum_mv = 0;
    int samples = 0;
    if (xSemaphoreTake(s_lock, 0) != pdTRUE) {
        return 0.0f;
    }
    for (int i = 0; i < FAST_SAMPLE_COUNT; i++) {
        int mv = 0;
        if (adc_oneshot_get_calibrated_result(s_unit, s_calibration, s_channel, &mv) == ESP_OK) {
            sum_mv += mv;
            samples++;
        }
    }
    xSemaphoreGive(s_lock);
    if (samples == 0) {
        return 0.0f;
    }
    const float pin_volts = (float)sum_mv / samples / 1000.0f;
    return pin_volts * (BAT_DIVIDER_TOP_OHMS + BAT_DIVIDER_BOTTOM_OHMS) / BAT_DIVIDER_BOTTOM_OHMS * BAT_CALIBRATION;
}
