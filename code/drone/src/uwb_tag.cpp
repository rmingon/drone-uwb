#include "uwb_tag.h"

#include <DW1000Ng.hpp>
#include <DW1000NgRTLS.hpp>

#include "uwb_profile.h"

static const uint8_t PIN_SS = 5;
static const uint8_t PIN_RST = 14;

static const uint16_t ANTENNA_DELAY = 16436;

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

static char eui_hex[UWB_EUI_HEX_LEN] = "";
static byte eui_bytes[8];
static volatile uint32_t cycles = 0;

static volatile uint32_t blink_rate = 200;

static void uwbTagTask(void *arg) {
    DW1000Ng::initializeNoInterrupt(PIN_SS, PIN_RST);
    DW1000Ng::applyConfiguration(UWB_RADIO_CONFIG);
    DW1000Ng::enableFrameFiltering(TAG_FRAME_FILTER);

    DW1000Ng::setEUI(eui_bytes);
    DW1000Ng::setNetworkId(RTLS_APP_ID);
    DW1000Ng::setAntennaDelay(ANTENNA_DELAY);

    DW1000Ng::setPreambleDetectionTimeout(UWB_PREAMBLE_DETECTION_TIMEOUT);
    DW1000Ng::setSfdDetectionTimeout(UWB_SFD_DETECTION_TIMEOUT);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(UWB_RECEIVE_FRAME_TIMEOUT_US);

    Serial.print("UWB radio profile: "); Serial.println(UWB_PROFILE_NAME);

    char msg[128];
    DW1000Ng::getPrintableDeviceIdentifier(msg);
    Serial.print("UWB device id: "); Serial.println(msg);
    DW1000Ng::getPrintableExtendedUniqueIdentifier(msg);
    Serial.print("UWB unique id: "); Serial.println(msg);

    for (;;) {
        RangeInfrastructureResult result = DW1000NgRTLS::tagTwrLocalize(UWB_FINAL_MESSAGE_DELAY_US);
        if (result.success) {
            cycles++;
            if (result.new_blink_rate > 0) {
                blink_rate = result.new_blink_rate;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(blink_rate));
    }
}

void uwbTagBegin(const uint8_t mac[6]) {
    eui_bytes[0] = mac[0];
    eui_bytes[1] = mac[1];
    eui_bytes[2] = mac[2];
    eui_bytes[3] = mac[3];
    eui_bytes[4] = mac[4];
    eui_bytes[5] = mac[5];
    eui_bytes[6] = 0x00;
    eui_bytes[7] = 0x01;

    for (int i = 0; i < 8; i++) {
        snprintf(eui_hex + i * 2, 3, "%02x", eui_bytes[i]);
    }

    xTaskCreatePinnedToCore(uwbTagTask, "uwb_tag", 4096, nullptr, 1, nullptr, 0);
}

const char *uwbTagEui() {
    return eui_hex;
}

uint32_t uwbTagCycles() {
    return cycles;
}
