#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LED_RED   0xff0000
#define LED_GREEN 0x00ff00
#define LED_BLUE  0x0000ff
#define LED_WHITE 0xe0e0e0

esp_err_t led_init(int gpio, uint16_t count);

void led_set_brightness(uint8_t brightness);

esp_err_t led_set_pixel(uint16_t index, uint32_t rgb);

#ifdef __cplusplus
}
#endif
