#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t wifi_start(const char *ssid, const char *password);

bool wifi_wait_connected(uint32_t timeout_ms);

bool wifi_is_connected(void);

esp_err_t wifi_get_mac(uint8_t mac[6]);

#ifdef __cplusplus
}
#endif
