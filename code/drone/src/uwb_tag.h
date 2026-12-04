#pragma once

#include <Arduino.h>

#define UWB_EUI_HEX_LEN 17

void uwbTagBegin(const uint8_t mac[6]);

const char *uwbTagEui();

uint32_t uwbTagCycles();
