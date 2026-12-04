#include "ota.h"

#include <stdio.h>

#include "esp_app_desc.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_timer.h"

static const char *TAG = "OTA";

#define HASH_CHARS 16

#define PROBATION_US (90LL * 1000 * 1000)

#define HTTP_TIMEOUT_MS 10000
#define REPORT_STEP     10

esp_err_t ota_run(const char *url, ota_report_t report)
{
    ESP_LOGI(TAG, "fetching %s", url);
    report("start", 0, NULL);

    esp_http_client_config_t http = {
        .url = url,
        .timeout_ms = HTTP_TIMEOUT_MS,
        .keep_alive_enable = true,
    };
    esp_https_ota_config_t config = {
        .http_config = &http,
    };

    esp_https_ota_handle_t handle = NULL;
    esp_err_t err = esp_https_ota_begin(&config, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cannot start: %s", esp_err_to_name(err));
        report("failed", 0, esp_err_to_name(err));
        return err;
    }

    int reported = 0;
    while ((err = esp_https_ota_perform(handle)) == ESP_ERR_HTTPS_OTA_IN_PROGRESS) {
        const int total = esp_https_ota_get_image_size(handle);
        const int done = esp_https_ota_get_image_len_read(handle);
        const int percent = total > 0 ? (int)((int64_t)done * 100 / total) : 0;
        if (percent >= reported + REPORT_STEP) {
            reported = percent - percent % REPORT_STEP;
            ESP_LOGI(TAG, "%d %%", reported);
            report("progress", reported, NULL);
        }
    }

    if (err == ESP_OK && !esp_https_ota_is_complete_data_received(handle)) {
        err = ESP_ERR_INVALID_SIZE;
    }
    if (err != ESP_OK) {
        esp_https_ota_abort(handle);
        ESP_LOGE(TAG, "download failed: %s", esp_err_to_name(err));
        report("failed", reported, esp_err_to_name(err));
        return err;
    }

    err = esp_https_ota_finish(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "image rejected: %s", esp_err_to_name(err));
        report("failed", 100, esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "image written, restarting into it");
    report("done", 100, NULL);
    return ESP_OK;
}

void ota_confirm(bool connected)
{
    static bool settled = false;
    if (settled) {
        return;
    }

    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) != ESP_OK ||
        state != ESP_OTA_IMG_PENDING_VERIFY) {
        settled = true;
        return;
    }

    if (connected) {
        ESP_LOGI(TAG, "back on the network, keeping this image");
        esp_ota_mark_app_valid_cancel_rollback();
        settled = true;
    } else if (esp_timer_get_time() > PROBATION_US) {
        ESP_LOGE(TAG, "no network with the new image, going back to the previous one");
        esp_ota_mark_app_invalid_rollback_and_reboot();
    }
}

const char *ota_running_version(void)
{
    return esp_app_get_description()->version;
}

const char *ota_running_build_time(void)
{
    static char text[40];
    const esp_app_desc_t *app = esp_app_get_description();
    snprintf(text, sizeof(text), "%s %s", app->date, app->time);
    return text;
}

const char *ota_running_hash(void)
{
    static char text[HASH_CHARS + 1];
    esp_app_get_elf_sha256(text, sizeof(text));
    return text;
}
