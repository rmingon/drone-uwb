#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UWB_TELEMETRY_MAGIC 0xD1
#define UWB_TELEMETRY_LEN   6

#define UWB_TELEMETRY_HAS_ALTITUDE 0x01
#define UWB_TELEMETRY_HAS_BATTERY  0x02

typedef struct {
    bool has_altitude;
    int16_t altitude_cm;
    bool has_battery;
    uint16_t battery_mv;
} uwb_telemetry_t;

static inline size_t uwb_telemetry_encode(const uwb_telemetry_t *telemetry, uint8_t out[UWB_TELEMETRY_LEN])
{
    const uint16_t altitude = (uint16_t)telemetry->altitude_cm;

    out[0] = UWB_TELEMETRY_MAGIC;
    out[1] = (telemetry->has_altitude ? UWB_TELEMETRY_HAS_ALTITUDE : 0) |
             (telemetry->has_battery ? UWB_TELEMETRY_HAS_BATTERY : 0);
    out[2] = (uint8_t)(altitude & 0xff);
    out[3] = (uint8_t)(altitude >> 8);
    out[4] = (uint8_t)(telemetry->battery_mv & 0xff);
    out[5] = (uint8_t)(telemetry->battery_mv >> 8);
    return UWB_TELEMETRY_LEN;
}

static inline bool uwb_telemetry_decode(const uint8_t *in, size_t len, uwb_telemetry_t *telemetry)
{
    if (len < UWB_TELEMETRY_LEN || in[0] != UWB_TELEMETRY_MAGIC) {
        return false;
    }

    telemetry->has_altitude = (in[1] & UWB_TELEMETRY_HAS_ALTITUDE) != 0;
    telemetry->altitude_cm = (int16_t)((uint16_t)in[2] | ((uint16_t)in[3] << 8));
    telemetry->has_battery = (in[1] & UWB_TELEMETRY_HAS_BATTERY) != 0;
    telemetry->battery_mv = (uint16_t)((uint16_t)in[4] | ((uint16_t)in[5] << 8));
    return true;
}
