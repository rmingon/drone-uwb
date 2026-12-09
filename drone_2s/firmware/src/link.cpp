#include "link.h"

#include <atomic>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#include "battery.h"
#include "bench.h"
#include "motors.h"
#include "net_config.h"
#include "ota.h"
#include "uwb_tag.h"
#include "wifi.h"

static const char *TAG = "link";

static const uint32_t TASK_STACK_BYTES = 8192;
static const UBaseType_t TASK_PRIORITY = 3;
static const BaseType_t TASK_CORE = 0;
static const int64_t HELLO_PERIOD_US = 2000 * 1000;
static const int64_t CONSOLE_TIMEOUT_US = 3000 * 1000;
static const size_t LOG_RING_BYTES = 8192;
static const size_t LOG_LINE_BYTES = 256;

static const char *reset_reason_name(void) {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON: return "power on";
        case ESP_RST_SW: return "software";
        case ESP_RST_PANIC: return "panic";
        case ESP_RST_INT_WDT: return "interrupt watchdog";
        case ESP_RST_TASK_WDT: return "task watchdog";
        case ESP_RST_WDT: return "watchdog";
        case ESP_RST_BROWNOUT: return "brown-out";
        case ESP_RST_DEEPSLEEP: return "deep sleep";
        case ESP_RST_EXT: return "external";
        default: return "unknown";
    }
}

static int s_socket = -1;
static char s_uniq[16];
static RingbufHandle_t s_logs;
static vprintf_like_t s_uart_vprintf;
static struct sockaddr_in s_console;
static std::atomic<bool> s_console_active{false};
static int64_t s_console_seen_us;

static int log_hook(const char *format, va_list args) {
    if (s_logs != nullptr) {
        char line[LOG_LINE_BYTES];
        va_list copy;
        va_copy(copy, args);
        const int length = vsnprintf(line, sizeof(line), format, copy);
        va_end(copy);
        if (length > 0) {
            xRingbufferSend(s_logs, line, strnlen(line, sizeof(line)), 0);
        }
    }
    return s_uart_vprintf(format, args);
}

static void send_to(const struct sockaddr_in *to, const char *type, cJSON *data) {
    cJSON *doc = cJSON_CreateObject();
    cJSON_AddStringToObject(doc, "uniq", s_uniq);
    cJSON_AddStringToObject(doc, "type", type);
    cJSON_AddItemToObject(doc, "data", data);
    char *payload = cJSON_PrintUnformatted(doc);
    cJSON_Delete(doc);
    if (payload != nullptr) {
        sendto(s_socket, payload, strlen(payload), 0, (const struct sockaddr *)to, sizeof(*to));
        cJSON_free(payload);
    }
}

static void send_console(const char *type, cJSON *data) {
    if (s_console_active) {
        send_to(&s_console, type, data);
    } else {
        cJSON_Delete(data);
    }
}

void link_send(const char *type, cJSON *data) {
    send_console(type, data);
}

static void send_hello(void) {
    cJSON *data = cJSON_CreateObject();
    cJSON_AddStringToObject(data, "version", ota_running_version());
    cJSON_AddStringToObject(data, "built", ota_running_build_time());
    cJSON_AddStringToObject(data, "hash", ota_running_hash());
    cJSON_AddNumberToObject(data, "battery", battery_read_volts());
    cJSON_AddNumberToObject(data, "uwb_address", uwb_tag_address());
    cJSON_AddBoolToObject(data, "busy", bench_busy());
    cJSON_AddStringToObject(data, "reset", reset_reason_name());

    struct sockaddr_in broadcast = {};
    broadcast.sin_family = AF_INET;
    broadcast.sin_port = htons(LINK_UDP_PORT);
    broadcast.sin_addr.s_addr = htonl(INADDR_BROADCAST);
    send_to(&broadcast, "hello", data);
}

static void forward_logs(void) {
    if (!s_console_active) {
        return;
    }
    size_t size = 0;
    char *item;
    while ((item = (char *)xRingbufferReceive(s_logs, &size, 0)) != nullptr) {
        char line[LOG_LINE_BYTES];
        const size_t length = size < sizeof(line) - 1 ? size : sizeof(line) - 1;
        memcpy(line, item, length);
        line[length] = '\0';
        vRingbufferReturnItem(s_logs, item);
        cJSON *data = cJSON_CreateObject();
        cJSON_AddStringToObject(data, "line", line);
        send_console("log", data);
    }
}

static void report_update(const char *state, int percent, const char *detail) {
    cJSON *data = cJSON_CreateObject();
    cJSON_AddStringToObject(data, "state", state);
    cJSON_AddNumberToObject(data, "progress", percent);
    if (detail != nullptr) {
        cJSON_AddStringToObject(data, "error", detail);
    }
    send_console("ota", data);
    forward_logs();
}

static void run_update(const cJSON *ota, const struct sockaddr_in *source) {
    const cJSON *port = cJSON_GetObjectItem(ota, "port");
    const cJSON *path = cJSON_GetObjectItem(ota, "path");
    if (!cJSON_IsNumber(port) || !cJSON_IsString(path) || path->valuestring[0] != '/') {
        ESP_LOGW(TAG, "malformed ota request");
        return;
    }
    if (bench_busy()) {
        report_update("failed", 0, "a bench test is running");
        return;
    }
    bench_stop("update");
    motors_stop();

    char address[16];
    inet_ntoa_r(source->sin_addr, address, sizeof(address));
    char url[128];
    snprintf(url, sizeof(url), "http://%s:%d%s", address, port->valueint, path->valuestring);
    if (ota_run(url, report_update) == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    }
}

static bool read_floats(const cJSON *array, float *out, int count) {
    if (!cJSON_IsArray(array) || cJSON_GetArraySize(array) != count) {
        return false;
    }
    for (int i = 0; i < count; i++) {
        const cJSON *item = cJSON_GetArrayItem(array, i);
        if (!cJSON_IsNumber(item)) {
            return false;
        }
        out[i] = (float)item->valuedouble;
    }
    return true;
}

static void set_gains(const cJSON *gains) {
    bench_gains_t wanted = {};
    const cJSON *rows = cJSON_GetObjectItem(gains, "mix");
    bool whole = cJSON_IsArray(rows) && cJSON_GetArraySize(rows) == 3;
    for (int i = 0; whole && i < 3; i++) {
        whole = read_floats(cJSON_GetArrayItem(rows, i), wanted.mix[i], BENCH_MOTOR_COUNT);
    }
    whole = whole && read_floats(cJSON_GetObjectItem(gains, "rate_p"), wanted.rate_p, 3) &&
            read_floats(cJSON_GetObjectItem(gains, "rate_i"), wanted.rate_i, 3) &&
            read_floats(cJSON_GetObjectItem(gains, "rate_d"), wanted.rate_d, 3) &&
            read_floats(cJSON_GetObjectItem(gains, "angle_p"), wanted.angle_p, 3) &&
            cJSON_IsNumber(cJSON_GetObjectItem(gains, "d_filter_s")) &&
            cJSON_IsNumber(cJSON_GetObjectItem(gains, "base"));
    if (!whole) {
        ESP_LOGW(TAG, "malformed gains");
        return;
    }
    wanted.d_filter_s = (float)cJSON_GetObjectItem(gains, "d_filter_s")->valuedouble;
    wanted.base = (float)cJSON_GetObjectItem(gains, "base")->valuedouble;
    read_floats(cJSON_GetObjectItem(gains, "trim"), wanted.trim, BENCH_MOTOR_COUNT);
    bench_gains(&wanted);
}

static void handle_packet(const char *packet, const struct sockaddr_in *source) {
    cJSON *doc = cJSON_Parse(packet);
    if (doc == nullptr) {
        return;
    }
    if (!s_console_active || s_console.sin_addr.s_addr != source->sin_addr.s_addr ||
        s_console.sin_port != source->sin_port) {
        char address[16];
        inet_ntoa_r(source->sin_addr, address, sizeof(address));
        s_console = *source;
        s_console_active = true;
        ESP_LOGI(TAG, "console is now %s:%u", address, ntohs(source->sin_port));
    }
    s_console_seen_us = esp_timer_get_time();
    bench_heartbeat();

    const cJSON *cmd = cJSON_GetObjectItem(doc, "cmd");
    if (cJSON_IsString(cmd)) {
        ESP_LOGI(TAG, "> %s", cmd->valuestring);
        bench_command(cmd->valuestring);
    }
    if (cJSON_IsTrue(cJSON_GetObjectItem(doc, "reboot"))) {
        bench_stop("reboot");
        ESP_LOGI(TAG, "restarting on request");
        forward_logs();
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    }
    const cJSON *gains = cJSON_GetObjectItem(doc, "gains");
    if (cJSON_IsObject(gains)) {
        set_gains(gains);
    }
    const cJSON *pos = cJSON_GetObjectItem(doc, "pos");
    if (cJSON_IsArray(pos) && cJSON_GetArraySize(pos) >= 2 && cJSON_IsNumber(cJSON_GetArrayItem(pos, 0)) &&
        cJSON_IsNumber(cJSON_GetArrayItem(pos, 1))) {
        const cJSON *gap = cJSON_GetArrayItem(pos, 2);
        bench_position((float)cJSON_GetArrayItem(pos, 0)->valuedouble / 1000.0f,
                       (float)cJSON_GetArrayItem(pos, 1)->valuedouble / 1000.0f,
                       cJSON_IsNumber(gap) ? (float)gap->valuedouble / 1000.0f : -1.0f);
    }
    const cJSON *ota = cJSON_GetObjectItem(doc, "ota");
    if (cJSON_IsObject(ota)) {
        run_update(ota, source);
    }
    cJSON_Delete(doc);
}

static void link_task(void *arg) {
    char packet[512];
    int64_t last_hello = 0;
    for (;;) {
        struct sockaddr_in source = {};
        socklen_t source_len = sizeof(source);
        int size;
        while ((size = recvfrom(s_socket, packet, sizeof(packet) - 1, 0, (struct sockaddr *)&source,
                                &source_len)) > 0) {
            packet[size] = '\0';
            handle_packet(packet, &source);
            source_len = sizeof(source);
        }

        const int64_t now = esp_timer_get_time();
        if (s_console_active && now - s_console_seen_us > CONSOLE_TIMEOUT_US) {
            s_console_active = false;
            ESP_LOGI(TAG, "console gone quiet");
        }
        if (wifi_is_connected() && now - last_hello > HELLO_PERIOD_US) {
            last_hello = now;
            send_hello();
        }
        forward_logs();
        ota_confirm(wifi_is_connected());
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void link_start(void) {
    ESP_ERROR_CHECK(wifi_start(WIFI_SSID, WIFI_PASSWORD));
    esp_wifi_set_ps(WIFI_PS_NONE);

    uint8_t mac[6];
    ESP_ERROR_CHECK(wifi_get_mac(mac));
    snprintf(s_uniq, sizeof(s_uniq), "%x%x%x%x%x%x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    s_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    ESP_ERROR_CHECK(s_socket >= 0 ? ESP_OK : ESP_FAIL);
    const int yes = 1;
    setsockopt(s_socket, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
    struct sockaddr_in local = {};
    local.sin_family = AF_INET;
    local.sin_port = htons(LINK_UDP_PORT);
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    ESP_ERROR_CHECK(bind(s_socket, (struct sockaddr *)&local, sizeof(local)) == 0 ? ESP_OK : ESP_FAIL);
    int nonblocking = 1;
    lwip_ioctl(s_socket, FIONBIO, &nonblocking);

    s_logs = xRingbufferCreate(LOG_RING_BYTES, RINGBUF_TYPE_NOSPLIT);
    s_uart_vprintf = esp_log_set_vprintf(log_hook);

    ESP_LOGI(TAG, "drone %s, firmware %s (%s, %s), udp port %d, last reset: %s", s_uniq, ota_running_version(),
             ota_running_hash(), ota_running_build_time(), LINK_UDP_PORT, reset_reason_name());
    xTaskCreatePinnedToCore(link_task, "link", TASK_STACK_BYTES, nullptr, TASK_PRIORITY, nullptr, TASK_CORE);
}
