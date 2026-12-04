#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "uwb_telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RANGING_EUI_HEX_LEN 17

typedef struct {
    uint16_t tag_address;
    double range;
    double raw_range;
    float rx_power;
    float fp_power;
    bool line_of_sight;
    bool is_anchor;
    bool has_telemetry;
    uwb_telemetry_t telemetry;
} ranging_measure_t;

typedef struct {
    char eui[RANGING_EUI_HEX_LEN];
    uint16_t address;
} ranging_tag_t;

void ranging_init(uint16_t antenna_delay);

bool ranging_poll(ranging_measure_t *out);

bool ranging_take_new_tag(ranging_tag_t *out);

void ranging_reannounce_tags(void);

void ranging_set_antenna_delay(uint16_t antenna_delay);
uint16_t ranging_get_antenna_delay(void);

#ifdef __cplusplus
}
#endif
