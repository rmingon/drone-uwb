#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "baro.h"
#include "battery.h"
#include "bench.h"
#include "i2c_bus.h"
#include "imu.h"
#include "led.h"
#include "link.h"
#include "motors.h"
#include "uwb_tag.h"

static const char *TAG = "drone";

static const uint32_t STATUS_PERIOD_MS = 1000;
static const uint32_t STATUS_STACK_BYTES = 4096;
static const UBaseType_t STATUS_PRIORITY = 1;
static const BaseType_t STATUS_CORE = 1;
static const uint8_t LED_LEVEL = 24;

static const char *state_name(uwb_tag_state_t state) {
    switch (state) {
        case UWB_TAG_STARTING: return "starting";
        case UWB_TAG_RADIO_FAULT: return "radio fault";
        case UWB_TAG_SEARCHING: return "searching";
        case UWB_TAG_RANGING: return "ranging";
    }
    return "unknown";
}

static void show_state(uwb_tag_state_t state) {
    switch (state) {
        case UWB_TAG_RADIO_FAULT: led_set(LED_LEVEL, 0, 0); break;
        case UWB_TAG_RANGING: led_set(0, LED_LEVEL, 0); break;
        default: led_set(0, 0, LED_LEVEL); break;
    }
}

static void status_task(void *arg) {
    for (;;) {
        const uwb_tag_state_t state = uwb_tag_state();
        show_state(state);
        if (baro_ready()) {
            ESP_LOGI(TAG, "baro %+.2f m, %.1f Pa, %.1f C", baro_altitude_m(), baro_pressure_pa(), baro_temperature_c());
        } else {
            ESP_LOGI(TAG, "baro not ready");
        }
        ESP_LOGI(TAG, "battery %.2f V | uwb %s, eui %s, address %u, last anchor %u | blinks %lu, answers %lu, ranges %lu, retries %lu, cycles %lu",
                 battery_read_volts(), state_name(state), uwb_tag_eui(), uwb_tag_address(), uwb_tag_last_anchor(),
                 (unsigned long)uwb_tag_attempts(), (unsigned long)uwb_tag_answers(),
                 (unsigned long)uwb_tag_ranges(), (unsigned long)uwb_tag_retries(), (unsigned long)uwb_tag_cycles());
        ESP_LOGI(TAG, "uwb asked %lu, ranges %lu, rounds %lu, full %lu | failed: no response %lu, bad response %lu, no confirm %lu, bad confirm %lu, late final %lu",
                 (unsigned long)uwb_tag_polls(), (unsigned long)uwb_tag_ranges(),
                 (unsigned long)uwb_tag_rounds(), (unsigned long)uwb_tag_cycles(),
                 (unsigned long)uwb_tag_failed(1), (unsigned long)uwb_tag_failed(2),
                 (unsigned long)uwb_tag_failed(3), (unsigned long)uwb_tag_failed(4),
                 (unsigned long)uwb_tag_failed(5));
        vTaskDelay(pdMS_TO_TICKS(STATUS_PERIOD_MS));
    }
}

extern "C" void app_main(void) {
    motors_init();
    battery_init();
    led_init();
    i2c_bus();
    imu_init();
    baro_start();
    uwb_tag_start();
    bench_start();
    link_start();
    xTaskCreatePinnedToCore(status_task, "status", STATUS_STACK_BYTES, nullptr, STATUS_PRIORITY, nullptr, STATUS_CORE);
}
