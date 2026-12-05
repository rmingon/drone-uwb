#include "uwb_tag.h"

#include <atomic>
#include <math.h>
#include <stdio.h>

#include <DW1000Ng.hpp>
#include <DW1000NgRTLS.hpp>
#include <DW1000NgRegisters.hpp>
#include <DW1000NgUtils.hpp>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "baro.h"
#include "battery.h"
#include "pins.h"
#include "uwb_profile.h"
#include "uwb_telemetry.h"

static_assert(DW1000NG_SPI_MODE == DW_SPI_MODE, "DW1000NG_SPI_MODE in platformio.ini must match DW_SPI_MODE in pins.h");

static const char *TAG = "uwb_tag";

static const uint32_t DEVICE_ID = 0xDECA0130;
static const uint16_t ANTENNA_DELAY = 16436;
static const uint32_t DEFAULT_BLINK_RATE_MS = 200;
static const int64_t RANGING_HOLD_US = 2000000;
static const uint32_t RADIO_RETRY_MS = 2000;
static const uint8_t MAX_CHAIN_LENGTH = 16;
static const uint8_t RANGE_ATTEMPTS = 3;
static const uint32_t TRACK_PAUSE_MS = 2;
static const int64_t TRACK_LOST_US = 1000000;
static const uint32_t TASK_STACK_BYTES = 8192;
static const UBaseType_t TASK_PRIORITY = 3;
static const BaseType_t TASK_CORE = 0;

static frame_filtering_configuration_t TAG_FRAME_FILTER = {
    false,
    false,
    true,
    false,
    false,
    false,
    false,
    false
};

static byte s_eui[8];
static char s_eui_hex[UWB_EUI_HEX_LEN] = "";
static std::atomic<bool> s_radio_ready{false};
static std::atomic<bool> s_radio_fault{false};
static std::atomic<uint32_t> s_attempts{0};
static std::atomic<uint32_t> s_answers{0};
static std::atomic<uint32_t> s_ranges{0};
static std::atomic<uint32_t> s_cycles{0};
static std::atomic<uint32_t> s_retries{0};
static std::atomic<uint32_t> s_blink_rate_ms{DEFAULT_BLINK_RATE_MS};
static std::atomic<int64_t> s_last_range_us{0};
static std::atomic<uint16_t> s_address{0};
static std::atomic<uint16_t> s_last_anchor{0};
static std::atomic<uint32_t> s_polls{0};
static std::atomic<uint32_t> s_rounds{0};
static std::atomic<uint32_t> s_failed[6];
static std::atomic<int64_t> s_quiet_until_us{0};
static const uint32_t QUIET_POLL_MS = 100;
static uint16_t s_chain[MAX_CHAIN_LENGTH];
static uint8_t s_chain_length;

static bool radio_begin(void) {
    DW1000Ng::initializeNoInterrupt(PIN_DW_SS, PIN_DW_RST);

    byte id[LEN_DEV_ID];
    DW1000Ng::readRegisterRaw(DEV_ID, NO_SUB, id, LEN_DEV_ID);
    const uint32_t device_id = (uint32_t)DW1000NgUtils::bytesAsValue(id, LEN_DEV_ID);
    if (device_id != DEVICE_ID) {
        ESP_LOGE(TAG, "DW1000 not found, DEV_ID 0x%08lx", (unsigned long)device_id);
        return false;
    }

    DW1000Ng::applyConfiguration(UWB_RADIO_CONFIG);
    DW1000Ng::enableFrameFiltering(TAG_FRAME_FILTER);
    DW1000Ng::setEUI(s_eui);
    DW1000Ng::setNetworkId(RTLS_APP_ID);
    DW1000Ng::setAntennaDelay(ANTENNA_DELAY);
    DW1000Ng::setPreambleDetectionTimeout(UWB_PREAMBLE_DETECTION_TIMEOUT);
    DW1000Ng::setSfdDetectionTimeout(UWB_SFD_DETECTION_TIMEOUT);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(UWB_RECEIVE_FRAME_TIMEOUT_US);

    char text[128];
    ESP_LOGI(TAG, "radio profile: %s", UWB_PROFILE_NAME);
    DW1000Ng::getPrintableDeviceIdentifier(text);
    ESP_LOGI(TAG, "device id: %s", text);
    DW1000Ng::getPrintableExtendedUniqueIdentifier(text);
    ESP_LOGI(TAG, "unique id: %s", text);
    DW1000Ng::getPrintableDeviceMode(text);
    ESP_LOGI(TAG, "device mode: %s", text);
    return true;
}

static void read_address(void) {
    byte address[2];
    DW1000Ng::getDeviceAddress(address);
    s_address = (uint16_t)DW1000NgUtils::bytesAsValue(address, 2);
}

static void load_telemetry(void) {
    uwb_telemetry_t telemetry = {};

    telemetry.has_altitude = baro_ready();
    if (telemetry.has_altitude) {
        const float cm = baro_altitude_m() * 100.0f;
        telemetry.altitude_cm = (int16_t)lroundf(fminf(fmaxf(cm, (float)INT16_MIN), (float)INT16_MAX));
    }

    const float millivolts = battery_read_volts() * 1000.0f;
    telemetry.has_battery = millivolts > 0.0f;
    telemetry.battery_mv = (uint16_t)lroundf(fminf(millivolts, (float)UINT16_MAX));

    byte payload[UWB_TELEMETRY_LEN];
    DW1000NgRTLS::setFinalPayload(payload, uwb_telemetry_encode(&telemetry, payload));
}

static RangeResult range_with_retries(uint16_t anchor) {
    RangeResult result = {false, false, 0, 0};
    for (uint8_t attempt = 0; attempt < RANGE_ATTEMPTS && !result.success; attempt++) {
        if (attempt > 0) {
            s_retries++;
        }
        result = DW1000NgRTLS::tagRangeSingle(anchor, UWB_FINAL_MESSAGE_DELAY_US);
    }
    return result;
}

static bool walk_chain(uint16_t anchor) {
    s_chain_length = 0;
    for (uint8_t hop = 0; hop < MAX_CHAIN_LENGTH; hop++) {
        const RangeResult result = range_with_retries(anchor);
        if (!result.success) {
            return false;
        }
        s_chain[s_chain_length++] = anchor;
        s_ranges++;
        s_last_anchor = anchor;
        s_last_range_us = esp_timer_get_time();
        if (!result.next) {
            s_cycles++;
            if (result.new_blink_rate > 0) {
                s_blink_rate_ms = result.new_blink_rate;
            }
            return true;
        }
        anchor = result.next_anchor;
    }
    return false;
}

static bool keep_quiet(void) {
    bool waited = false;
    while (esp_timer_get_time() < s_quiet_until_us) {
        vTaskDelay(pdMS_TO_TICKS(QUIET_POLL_MS));
        waited = true;
    }
    return waited;
}

static void track(void) {
    ESP_LOGI(TAG, "%u anchors known, asking each one in turn without waiting to be called", s_chain_length);
    int64_t heard_us = esp_timer_get_time();
    while (esp_timer_get_time() - heard_us < TRACK_LOST_US) {
        if (keep_quiet()) {
            heard_us = esp_timer_get_time();
        }
        load_telemetry();
        bool all = true;
        for (uint8_t i = 0; i < s_chain_length; i++) {
            const RangeResult result = DW1000NgRTLS::tagRangeSingle(s_chain[i], UWB_FINAL_MESSAGE_DELAY_US);
            s_polls++;
            if (result.success) {
                s_ranges++;
                s_last_anchor = s_chain[i];
                heard_us = esp_timer_get_time();
                s_last_range_us = heard_us;
            } else {
                all = false;
                s_failed[DW1000NgRTLS::tagLastRangeStage() % 6]++;
            }
            vTaskDelay(pdMS_TO_TICKS(TRACK_PAUSE_MS));
        }
        s_rounds++;
        if (all) {
            s_cycles++;
        }
    }
    ESP_LOGW(TAG, "no anchor answered for %lld ms, calling again", (long long)(TRACK_LOST_US / 1000));
}

static void uwb_tag_task(void *arg) {
    while (!radio_begin()) {
        s_radio_fault = true;
        vTaskDelay(pdMS_TO_TICKS(RADIO_RETRY_MS));
    }
    s_radio_fault = false;
    s_radio_ready = true;

    for (;;) {
        keep_quiet();
        s_attempts++;
        load_telemetry();
        const RangeRequestResult request = DW1000NgRTLS::tagRangeRequest();
        if (request.success) {
            s_answers++;
            read_address();
            if (walk_chain(request.target_anchor)) {
                track();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(s_blink_rate_ms.load()));
    }
}

void uwb_tag_start(void) {
    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
    for (int i = 0; i < 6; i++) {
        s_eui[i] = mac[i];
    }
    s_eui[6] = 0x00;
    s_eui[7] = 0x01;
    for (int i = 0; i < 8; i++) {
        snprintf(s_eui_hex + i * 2, 3, "%02x", s_eui[i]);
    }

    xTaskCreatePinnedToCore(uwb_tag_task, "uwb_tag", TASK_STACK_BYTES, nullptr, TASK_PRIORITY, nullptr, TASK_CORE);
}

uwb_tag_state_t uwb_tag_state(void) {
    if (s_radio_fault) {
        return UWB_TAG_RADIO_FAULT;
    }
    if (!s_radio_ready) {
        return UWB_TAG_STARTING;
    }
    if (s_ranges > 0 && esp_timer_get_time() - s_last_range_us < RANGING_HOLD_US) {
        return UWB_TAG_RANGING;
    }
    return UWB_TAG_SEARCHING;
}

const char *uwb_tag_eui(void) {
    return s_eui_hex;
}

uint16_t uwb_tag_address(void) {
    return s_address;
}

uint16_t uwb_tag_last_anchor(void) {
    return s_last_anchor;
}

uint32_t uwb_tag_attempts(void) {
    return s_attempts;
}

uint32_t uwb_tag_answers(void) {
    return s_answers;
}

uint32_t uwb_tag_ranges(void) {
    return s_ranges;
}

uint32_t uwb_tag_cycles(void) {
    return s_cycles;
}

uint32_t uwb_tag_retries(void) {
    return s_retries;
}

uint32_t uwb_tag_polls(void) {
    return s_polls;
}

uint32_t uwb_tag_rounds(void) {
    return s_rounds;
}

void uwb_tag_quiet(uint32_t seconds) {
    s_quiet_until_us = esp_timer_get_time() + (int64_t)seconds * 1000000;
}

uint32_t uwb_tag_failed(uint8_t stage) {
    return stage < 6 ? s_failed[stage].load() : 0;
}
