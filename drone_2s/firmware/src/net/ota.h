#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*ota_report_t)(const char *state, int percent, const char *detail);

esp_err_t ota_run(const char *url, ota_report_t report);

void ota_confirm(bool connected);

const char *ota_running_version(void);
const char *ota_running_build_time(void);
const char *ota_running_hash(void);

#ifdef __cplusplus
}
#endif
