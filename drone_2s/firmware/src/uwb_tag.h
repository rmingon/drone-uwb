#pragma once

#include <stdbool.h>
#include <stdint.h>

#define UWB_EUI_HEX_LEN 17

typedef enum {
    UWB_TAG_STARTING,
    UWB_TAG_RADIO_FAULT,
    UWB_TAG_SEARCHING,
    UWB_TAG_RANGING,
} uwb_tag_state_t;

void uwb_tag_start(void);
uwb_tag_state_t uwb_tag_state(void);
const char *uwb_tag_eui(void);
uint16_t uwb_tag_address(void);
uint16_t uwb_tag_last_anchor(void);
uint32_t uwb_tag_attempts(void);
uint32_t uwb_tag_answers(void);
uint32_t uwb_tag_ranges(void);
uint32_t uwb_tag_cycles(void);
uint32_t uwb_tag_retries(void);
uint32_t uwb_tag_polls(void);
uint32_t uwb_tag_rounds(void);
uint32_t uwb_tag_failed(uint8_t stage);
void uwb_tag_quiet(uint32_t seconds);
