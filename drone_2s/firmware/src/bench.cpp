#include "bench.h"

#include <atomic>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "baro.h"
#include "battery.h"
#include "imu.h"
#include "link.h"
#include "motors.h"
#include "uwb_tag.h"

static const char *TAG = "bench";

static const size_t COMMAND_LEN = 64;
static const uint32_t TASK_STACK_BYTES = 6144;
static const UBaseType_t TASK_PRIORITY = 4;
static const BaseType_t TASK_CORE = 1;

static const float BATTERY_MIN_VOLTS = 6.0f;
static const float BATTERY_MAX_VOLTS = 8.6f;

static const uint8_t PULSE_DEFAULT_DUTY = 40;
static const uint8_t PULSE_MAX_DUTY = 60;
static const uint32_t PULSE_BEFORE_MS = 300;
static const uint32_t PULSE_SPINUP_MS = 150;
static const uint32_t PULSE_DURING_MS = 350;

static const uint8_t THRUST_MAX_DUTY = 128;
static const uint32_t THRUST_RAMP_MS = 300;
static const uint32_t THRUST_HOLD_MS = 3000;

static const float TAKEOFF_MAX_MOTOR_VOLTS = 3.7f;
static const uint8_t TAKEOFF_MAX_DUTY = 128;
static const uint8_t TAKEOFF_START_DUTY = 40;
static const uint32_t TAKEOFF_STEP_MS = 60;
static const uint32_t TAKEOFF_HOLD_MS = 1500;
static const float TAKEOFF_GYRO_DPS = 100.0f;
static const float TAKEOFF_TILT_DEG = 6.0f;
static const float TAKEOFF_TILT_TAU_S = 0.5f;
static const float TAKEOFF_LIFT_G = 0.05f;
static const uint32_t TAKEOFF_LIFT_WINDOW_MS = 300;
static const size_t TAKEOFF_LIFT_SAMPLES = 256;
static const uint32_t TAKEOFF_ROTATION_HOLD_MS = 30;
static const uint32_t TAKEOFF_SETTLE_MS = 500;
static const float TAKEOFF_FILTER_S = 0.020f;

static QueueHandle_t s_queue;
static std::atomic<int64_t> s_heartbeat_us{0};
static std::atomic<bool> s_abort{false};
static std::atomic<bool> s_land{false};
static std::atomic<bool> s_busy{false};
static const char *volatile s_abort_reason = "";

static void all_motors(uint8_t duty) {
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        motors_set(i, duty);
    }
}

static bool keep_running(const char **why) {
    if (s_abort) {
        *why = s_abort_reason;
        return false;
    }
    if (esp_timer_get_time() - s_heartbeat_us > (int64_t)BENCH_LINK_TIMEOUT_MS * 1000) {
        *why = "link lost";
        return false;
    }
    return true;
}

static bool wait_running(uint32_t ms, const char **why) {
    const int64_t end = esp_timer_get_time() + (int64_t)ms * 1000;
    while (esp_timer_get_time() < end) {
        if (!keep_running(why)) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return true;
}

static bool supply_ok(const char *name, float *volts) {
    *volts = battery_read_volts();
    if (*volts < BATTERY_MIN_VOLTS || *volts > BATTERY_MAX_VOLTS) {
        ESP_LOGW(TAG, "%s: refused, BAT+ is %.2f V (2S pack between %.1f and %.1f V required)", name, *volts,
                 BATTERY_MIN_VOLTS, BATTERY_MAX_VOLTS);
        return false;
    }
    return true;
}

struct Window {
    uint32_t samples;
    float rms[6];
    float battery_mean;
    float battery_min;
};

static bool sample_window(uint32_t ms, Window *w, const char **why) {
    double sum[6] = {};
    double squares[6] = {};
    double battery_sum = 0;
    uint32_t battery_count = 0;
    *w = {};
    w->battery_min = 1e9f;
    const int64_t end = esp_timer_get_time() + (int64_t)ms * 1000;
    while (esp_timer_get_time() < end) {
        if (!keep_running(why)) {
            return false;
        }
        const float volts = battery_read_volts();
        battery_sum += volts;
        battery_count++;
        w->battery_min = fminf(w->battery_min, volts);
        float g[3], a[3];
        if (imu_read(g, a)) {
            const float v[6] = {g[0], g[1], g[2], a[0], a[1], a[2]};
            for (int i = 0; i < 6; i++) {
                sum[i] += v[i];
                squares[i] += (double)v[i] * v[i];
            }
            w->samples++;
        }
        vTaskDelay(1);
    }
    for (int i = 0; i < 6 && w->samples > 0; i++) {
        const double mean = sum[i] / w->samples;
        const double variance = squares[i] / w->samples - mean * mean;
        w->rms[i] = variance > 0 ? sqrt(variance) : 0;
    }
    w->battery_mean = battery_count ? battery_sum / battery_count : 0;
    return true;
}

static void log_window(const char *label, const Window &w) {
    ESP_LOGI(TAG, "  %-6s BAT+ mean %.2f V min %.2f V | gyro rms %.1f %.1f %.1f deg/s | acc rms %.3f %.3f %.3f g "
                  "(%lu samples)",
             label, w.battery_mean, w.battery_min, w.rms[0], w.rms[1], w.rms[2], w.rms[3], w.rms[4], w.rms[5],
             (unsigned long)w.samples);
}

static void pulse(uint8_t mask, uint8_t duty) {
    char name[16];
    if (mask == 0x0F) {
        snprintf(name, sizeof(name), "motors 1-4");
    } else {
        snprintf(name, sizeof(name), "motor %d", __builtin_ctz(mask) + 1);
    }
    float volts;
    if (!supply_ok(name, &volts)) {
        return;
    }
    if (duty > PULSE_MAX_DUTY) {
        duty = PULSE_MAX_DUTY;
    }
    ESP_LOGI(TAG, "%s: duty %u/255 (about %.2f V average) for %lu ms", name, duty, volts * duty / 255.0f,
             (unsigned long)(PULSE_SPINUP_MS + PULSE_DURING_MS));

    const char *why = nullptr;
    Window before, during;
    if (!sample_window(PULSE_BEFORE_MS, &before, &why)) {
        ESP_LOGW(TAG, "%s: not started, %s", name, why);
        return;
    }
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        if (mask & (1 << i)) {
            motors_set(i, duty);
        }
    }
    const bool done = wait_running(PULSE_SPINUP_MS, &why) && sample_window(PULSE_DURING_MS, &during, &why);
    motors_stop();
    if (!done) {
        ESP_LOGW(TAG, "%s: STOPPED, %s", name, why);
        return;
    }
    log_window("before", before);
    log_window("during", during);
    ESP_LOGI(TAG, "  sag mean %.2f V, worst %.2f V", before.battery_mean - during.battery_mean,
             before.battery_mean - during.battery_min);
}

static void thrust(uint8_t duty) {
    float rest;
    if (!supply_ok("thrust", &rest)) {
        return;
    }
    if (duty > THRUST_MAX_DUTY) {
        duty = THRUST_MAX_DUTY;
    }
    ESP_LOGI(TAG, "thrust: ramp to duty %u/255 (about %.2f V average) in %lu ms, hold %lu ms", duty,
             rest * duty / 255.0f, (unsigned long)THRUST_RAMP_MS, (unsigned long)THRUST_HOLD_MS);

    const char *why = nullptr;
    bool running = true;
    const int64_t ramp_start = esp_timer_get_time();
    for (;;) {
        const int64_t elapsed_ms = (esp_timer_get_time() - ramp_start) / 1000;
        if (elapsed_ms >= THRUST_RAMP_MS) {
            break;
        }
        all_motors((uint8_t)(duty * elapsed_ms / THRUST_RAMP_MS));
        if (!(running = wait_running(10, &why))) {
            break;
        }
    }
    double battery_sum = 0;
    float battery_min = 1e9f;
    float gyro_worst = 0;
    uint32_t windows = 0;
    if (running) {
        all_motors(duty);
        const int64_t hold_end = esp_timer_get_time() + (int64_t)THRUST_HOLD_MS * 1000;
        while (esp_timer_get_time() < hold_end) {
            Window w;
            if (!(running = sample_window(100, &w, &why))) {
                break;
            }
            battery_sum += w.battery_mean;
            battery_min = fminf(battery_min, w.battery_min);
            gyro_worst = fmaxf(gyro_worst, fmaxf(w.rms[0], fmaxf(w.rms[1], w.rms[2])));
            windows++;
        }
    }
    motors_stop();
    if (!running) {
        ESP_LOGW(TAG, "thrust: STOPPED, %s", why);
        return;
    }
    const float mean = windows ? battery_sum / windows : 0;
    ESP_LOGI(TAG, "thrust: done | BAT+ rest %.2f V, under load mean %.2f V min %.2f V (sag %.2f V) | "
                  "motor average %.2f V | worst gyro rms %.1f deg/s",
             rest, mean, battery_min, rest - mean, mean * duty / 255.0f, gyro_worst);
}

static bool imu_reference(const char *name, float bias[3], float gravity[3], float up[3]) {
    uint32_t n = 0;
    for (int i = 0; i < 3; i++) {
        bias[i] = gravity[i] = 0;
    }
    const int64_t end = esp_timer_get_time() + 500 * 1000;
    while (esp_timer_get_time() < end) {
        float g[3], a[3];
        if (imu_read(g, a)) {
            for (int i = 0; i < 3; i++) {
                bias[i] += g[i];
                gravity[i] += a[i];
            }
            n++;
        }
        vTaskDelay(1);
    }
    if (n < 50) {
        ESP_LOGW(TAG, "%s: refused, only %lu IMU samples at rest", name, (unsigned long)n);
        return false;
    }
    for (int i = 0; i < 3; i++) {
        bias[i] /= n;
        gravity[i] /= n;
    }
    const float norm = sqrtf(gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2]);
    if (norm < 0.5f) {
        ESP_LOGW(TAG, "%s: refused, gravity reads %.2f g at rest", name, norm);
        return false;
    }
    for (int i = 0; i < 3; i++) {
        up[i] = gravity[i] / norm;
    }
    return true;
}

static const uint8_t TRACE_DEFAULT_DUTY = 50;
static const uint32_t TRACE_LEAD_MS = 200;
static const uint32_t TRACE_HOLD_MS = 2000;
static const uint32_t TRACE_STEP_MS = 20;
static const size_t TRACE_POINTS = (TRACE_LEAD_MS + TRACE_HOLD_MS) / TRACE_STEP_MS;

struct TracePoint {
    int16_t t_ms;
    int16_t gyro[3];
    int16_t angle[2];
    int16_t lift_mg;
    int16_t lateral_mg;
    int16_t gyro_pp[3];
};

static void trace(uint8_t duty) {
    float rest;
    if (!supply_ok("trace", &rest)) {
        return;
    }
    if (!imu_init()) {
        ESP_LOGW(TAG, "trace: refused, the IMU is not ready");
        return;
    }
    if (duty > PULSE_MAX_DUTY) {
        duty = PULSE_MAX_DUTY;
    }
    float bias[3], gravity[3], up[3];
    if (!imu_reference("trace", bias, gravity, up)) {
        return;
    }
    static TracePoint points[TRACE_POINTS];
    ESP_LOGI(TAG, "trace: duty %u/255 (about %.2f V average) for %lu ms, a point every %lu ms", duty,
             rest * duty / 255.0f, (unsigned long)TRACE_HOLD_MS, (unsigned long)TRACE_STEP_MS);

    float gyro_f[3] = {0, 0, 0};
    float accel_f[3] = {gravity[0], gravity[1], gravity[2]};
    float angle[2] = {0, 0};
    float gyro_min[3], gyro_max[3];
    for (int i = 0; i < 3; i++) {
        gyro_min[i] = 1e9f;
        gyro_max[i] = -1e9f;
    }
    size_t count = 0;
    const char *why = nullptr;
    bool motors_on = false;
    const int64_t lead_start = esp_timer_get_time();
    const int64_t motor_start = lead_start + (int64_t)TRACE_LEAD_MS * 1000;
    const int64_t end = motor_start + (int64_t)TRACE_HOLD_MS * 1000;
    int64_t last_sample = lead_start;
    int64_t next_point = lead_start + (int64_t)TRACE_STEP_MS * 1000;

    for (;;) {
        if (!keep_running(&why)) {
            break;
        }
        const int64_t now = esp_timer_get_time();
        if (now >= end || count >= TRACE_POINTS) {
            break;
        }
        if (!motors_on && now >= motor_start) {
            all_motors(duty);
            motors_on = true;
        }
        float g[3], a[3];
        if (!imu_read(g, a)) {
            continue;
        }
        const int64_t sampled = esp_timer_get_time();
        const float dt = (sampled - last_sample) * 1e-6f;
        last_sample = sampled;
        const float k = fminf(1.0f, dt / TAKEOFF_FILTER_S);
        for (int i = 0; i < 3; i++) {
            gyro_f[i] += k * ((g[i] - bias[i]) - gyro_f[i]);
            accel_f[i] += k * (a[i] - accel_f[i]);
            gyro_min[i] = fminf(gyro_min[i], g[i]);
            gyro_max[i] = fmaxf(gyro_max[i], g[i]);
        }
        angle[0] += gyro_f[0] * dt;
        angle[1] += gyro_f[1] * dt;

        if (sampled >= next_point) {
            next_point += (int64_t)TRACE_STEP_MS * 1000;
            float delta[3];
            for (int i = 0; i < 3; i++) {
                delta[i] = accel_f[i] - gravity[i];
            }
            const float lift = delta[0] * up[0] + delta[1] * up[1] + delta[2] * up[2];
            const float lx = delta[0] - lift * up[0], ly = delta[1] - lift * up[1], lz = delta[2] - lift * up[2];
            TracePoint &p = points[count++];
            p.t_ms = (int16_t)((sampled - motor_start) / 1000);
            for (int i = 0; i < 3; i++) {
                p.gyro[i] = (int16_t)lroundf(gyro_f[i] * 10);
                p.gyro_pp[i] = (int16_t)lroundf((gyro_max[i] - gyro_min[i]) * 10);
                gyro_min[i] = 1e9f;
                gyro_max[i] = -1e9f;
            }
            p.angle[0] = (int16_t)lroundf(angle[0] * 10);
            p.angle[1] = (int16_t)lroundf(angle[1] * 10);
            p.lift_mg = (int16_t)lroundf(lift * 1000);
            p.lateral_mg = (int16_t)lroundf(sqrtf(lx * lx + ly * ly + lz * lz) * 1000);
        }
        vTaskDelay(1);
    }
    motors_stop();
    if (why != nullptr) {
        ESP_LOGW(TAG, "trace: STOPPED, %s", why);
    }
    ESP_LOGI(TAG, "trace: t_ms | gyro x y z (filtered, deg/s) | roll pitch (deg) | up lat (mg) | gyro p-p x y z (raw, deg/s)");
    for (size_t i = 0; i < count; i++) {
        const TracePoint &p = points[i];
        ESP_LOGI(TAG, "trace: %5d | %+6.1f %+6.1f %+6.1f | %+5.1f %+5.1f | %+4d %4d | %5.1f %5.1f %5.1f", p.t_ms,
                 p.gyro[0] / 10.0f, p.gyro[1] / 10.0f, p.gyro[2] / 10.0f, p.angle[0] / 10.0f, p.angle[1] / 10.0f,
                 p.lift_mg, p.lateral_mg, p.gyro_pp[0] / 10.0f, p.gyro_pp[1] / 10.0f, p.gyro_pp[2] / 10.0f);
        vTaskDelay(pdMS_TO_TICKS(8));
    }
}

static void takeoff(void) {
    float rest;
    if (!supply_ok("takeoff", &rest)) {
        return;
    }
    if (!imu_init()) {
        ESP_LOGW(TAG, "takeoff: refused, the IMU is not ready");
        return;
    }
    const uint8_t max_duty =
        (uint8_t)fminf(TAKEOFF_MAX_DUTY, floorf(TAKEOFF_MAX_MOTOR_VOLTS / rest * 255.0f));

    float bias[3], gravity[3], up[3];
    if (!imu_reference("takeoff", bias, gravity, up)) {
        return;
    }

    ESP_LOGI(TAG, "takeoff: BAT+ rest %.2f V, ramp duty %u -> %u (motor average max %.2f V), +1 every %lu ms",
             rest, TAKEOFF_START_DUTY, max_duty, rest * max_duty / 255.0f, (unsigned long)TAKEOFF_STEP_MS);

    float gyro_f[3] = {0, 0, 0};
    float accel_f[3] = {gravity[0], gravity[1], gravity[2]};
    float est[3] = {up[0], up[1], up[2]};
    float tilt = 0;
    float peak_gyro = 0, peak_tilt = 0, peak_lift = 0, peak_lift_mean = 0, peak_lateral = 0;
    int64_t gyro_over_us = 0, tilt_over_us = 0;
    bool settled = false;
    int64_t settled_at = 0;
    static struct {
        int64_t at;
        float lift;
    } window[TAKEOFF_LIFT_SAMPLES];
    size_t window_first = 0, window_count = 0;
    double window_sum = 0;
    double battery_sum = 0;
    uint32_t battery_count = 0;
    float battery_min = 1e9f;
    const char *reason = nullptr;
    char detail[96] = "";
    uint8_t duty = TAKEOFF_START_DUTY;
    all_motors(duty);
    const int64_t start = esp_timer_get_time();
    int64_t last_step = start;
    int64_t top_reached = 0;
    int64_t last_sample = start;

    while (reason == nullptr) {
        if (!keep_running(&reason)) {
            break;
        }
        const int64_t now = esp_timer_get_time();
        if (duty < max_duty && now - last_step >= (int64_t)TAKEOFF_STEP_MS * 1000) {
            duty++;
            last_step = now;
            all_motors(duty);
            if (duty == max_duty) {
                top_reached = now;
            }
        }
        if (top_reached && now - top_reached >= (int64_t)TAKEOFF_HOLD_MS * 1000) {
            reason = "top reached, nothing moved";
            break;
        }

        const float volts = battery_read_volts();
        battery_sum += volts;
        battery_count++;
        battery_min = fminf(battery_min, volts);

        float g[3], a[3];
        if (!imu_read(g, a)) {
            continue;
        }
        const int64_t sampled = esp_timer_get_time();
        const float dt = (sampled - last_sample) * 1e-6f;
        last_sample = sampled;
        const float k = fminf(1.0f, dt / TAKEOFF_FILTER_S);
        float delta[3];
        for (int i = 0; i < 3; i++) {
            gyro_f[i] += k * ((g[i] - bias[i]) - gyro_f[i]);
            accel_f[i] += k * (a[i] - accel_f[i]);
            delta[i] = accel_f[i] - gravity[i];
        }
        {
            const float rad = 3.14159265f / 180.0f;
            const float w[3] = {(g[0] - bias[0]) * rad, (g[1] - bias[1]) * rad, (g[2] - bias[2]) * rad};
            const float v[3] = {est[0] + (est[1] * w[2] - est[2] * w[1]) * dt,
                                est[1] + (est[2] * w[0] - est[0] * w[2]) * dt,
                                est[2] + (est[0] * w[1] - est[1] * w[0]) * dt};
            const float a_norm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
            const float c = fminf(1.0f, dt / TAKEOFF_TILT_TAU_S);
            float n2 = 0;
            for (int i = 0; i < 3; i++) {
                est[i] = v[i] + (a_norm > 0.1f ? (a[i] / a_norm - v[i]) * c : 0);
                n2 += est[i] * est[i];
            }
            const float n = sqrtf(n2);
            float dot = 0;
            for (int i = 0; i < 3; i++) {
                est[i] /= n;
                dot += est[i] * up[i];
            }
            tilt = acosf(fminf(1.0f, dot)) / rad;
        }

        if (!settled) {
            if (sampled - start < (int64_t)TAKEOFF_SETTLE_MS * 1000) {
                vTaskDelay(1);
                continue;
            }
            settled = true;
            settled_at = sampled;
        }

        const float lift = delta[0] * up[0] + delta[1] * up[1] + delta[2] * up[2];
        const float lx = delta[0] - lift * up[0], ly = delta[1] - lift * up[1], lz = delta[2] - lift * up[2];
        const float lateral = sqrtf(lx * lx + ly * ly + lz * lz);
        const float gyro_worst = fmaxf(fabsf(gyro_f[0]), fmaxf(fabsf(gyro_f[1]), fabsf(gyro_f[2])));
        const float tilt_worst = tilt;
        peak_gyro = fmaxf(peak_gyro, gyro_worst);
        peak_tilt = fmaxf(peak_tilt, tilt_worst);
        peak_lift = fmaxf(peak_lift, lift);
        peak_lateral = fmaxf(peak_lateral, lateral);

        const int64_t step_us = (int64_t)(dt * 1e6f);
        gyro_over_us = gyro_worst > TAKEOFF_GYRO_DPS ? gyro_over_us + step_us : 0;
        tilt_over_us = tilt_worst > TAKEOFF_TILT_DEG ? tilt_over_us + step_us : 0;

        const int64_t window_us = (int64_t)TAKEOFF_LIFT_WINDOW_MS * 1000;
        while (window_count > 0 &&
               (window_count == TAKEOFF_LIFT_SAMPLES || window[window_first].at < sampled - window_us)) {
            window_sum -= window[window_first].lift;
            window_first = (window_first + 1) % TAKEOFF_LIFT_SAMPLES;
            window_count--;
        }
        const size_t slot = (window_first + window_count) % TAKEOFF_LIFT_SAMPLES;
        window[slot].at = sampled;
        window[slot].lift = lift;
        window_sum += lift;
        window_count++;
        const bool window_full = sampled - settled_at >= window_us;
        const float lift_mean = window_sum / window_count;
        if (window_full) {
            peak_lift_mean = fmaxf(peak_lift_mean, lift_mean);
        }

        if (gyro_over_us >= (int64_t)TAKEOFF_ROTATION_HOLD_MS * 1000) {
            reason = "rotation";
            snprintf(detail, sizeof(detail), "gyro %+.0f %+.0f %+.0f deg/s", gyro_f[0], gyro_f[1], gyro_f[2]);
        } else if (tilt_over_us >= (int64_t)TAKEOFF_ROTATION_HOLD_MS * 1000) {
            reason = "tilt";
            snprintf(detail, sizeof(detail), "tilt %.1f deg", tilt);
        } else if (window_full && lift_mean > TAKEOFF_LIFT_G) {
            reason = "lift-off";
            snprintf(detail, sizeof(detail), "upward %+.3f g averaged over %lu ms (%u samples)", lift_mean,
                     (unsigned long)TAKEOFF_LIFT_WINDOW_MS, (unsigned)window_count);
        }
        vTaskDelay(1);
    }
    motors_stop();

    const float mean = battery_count ? battery_sum / battery_count : 0;
    ESP_LOGI(TAG, "takeoff: STOP at duty %u/255 after %lld ms, reason: %s%s%s", duty,
             (esp_timer_get_time() - start) / 1000, reason, detail[0] ? ", " : "", detail);
    ESP_LOGI(TAG, "  BAT+ under load mean %.2f V min %.2f V | motor average at stop about %.2f V", mean,
             battery_min, mean * duty / 255.0f);
    ESP_LOGI(TAG, "  peaks after spin-up: filtered gyro %.1f deg/s, tilt %.1f deg, upward %+.3f g averaged "
                  "(%+.3f g instant), lateral %.3f g",
             peak_gyro, peak_tilt, peak_lift_mean, peak_lift, peak_lateral);
}

static const uint32_t IDENT_RATE_HZ = 500;
static const uint32_t IDENT_RAMP_MS = 300;
static const uint32_t IDENT_SETTLE_MS = 700;
static const uint32_t IDENT_PULSE_MS = 80;
static const uint32_t IDENT_REST_MS[MOTOR_COUNT] = {180, 300, 220, 260};
static const uint32_t IDENT_REST_MEAN_MS = 240;
static const uint32_t IDENT_ROUNDS = 4;
static const uint8_t IDENT_DEFAULT_BASE = 55;
static const uint8_t IDENT_DEFAULT_DELTA = 15;
static const uint8_t IDENT_MAX_BASE = 90;
static const uint8_t IDENT_MAX_DELTA = 30;
static const uint8_t IDENT_MAX_DUTY = 128;
static const float IDENT_MAX_MOTOR_VOLTS = 3.7f;
static const int8_t IDENT_SIGN[3][MOTOR_COUNT] = {{+1, -1, +1, -1}, {+1, +1, -1, -1}, {+1, -1, -1, +1}};
static const float IDENT_DAMP[3] = {0.05f, 0.05f, 0.30f};
static const float IDENT_YAW_HOLD = 0.30f;
static const float IDENT_YAW_HOLD_MAX_DUTY = 12.0f;
static const long IDENT_DEFAULT_DAMP_PERCENT = 100;
static const long IDENT_MAX_DAMP_PERCENT = 150;
static const float IDENT_DAMP_MAX_DUTY = 25.0f;
static const uint32_t IDENT_BIAS_MS = 500;
static const float IDENT_MAX_RATE_DPS = 500.0f;
static const float IDENT_UNITS_PER_DPS = 20.0f;
static const UBaseType_t IDENT_PRIORITY = 7;
static const uint32_t IDENT_STEP_MS = 1000 / IDENT_RATE_HZ;
static const uint32_t IDENT_SLOT_MEAN_MS = 2 * IDENT_PULSE_MS + IDENT_REST_MEAN_MS;
static const size_t IDENT_SAMPLES =
    (IDENT_RAMP_MS + IDENT_SETTLE_MS + IDENT_ROUNDS * MOTOR_COUNT * IDENT_SLOT_MEAN_MS) / IDENT_STEP_MS;
static const size_t IDENT_CHUNK = 30;
static const size_t IDENT_WIDTH = 8;

static const uint8_t IDENT_STATE_REST = 0 << 2;
static const uint8_t IDENT_STATE_PLUS = 1 << 2;
static const uint8_t IDENT_STATE_MINUS = 2 << 2;
static const uint8_t IDENT_STATE_AFTER = 3 << 2;
static const uint8_t IDENT_MISSED = 1 << 6;
static const uint8_t IDENT_RAMPING = 1 << 7;

struct IdentSample {
    int16_t gyro[3];
    uint8_t phase;
    uint8_t duty[MOTOR_COUNT];
};

static const size_t HOP_SAMPLES = 5500;
static IdentSample s_ident[HOP_SAMPLES];
static size_t s_ident_count;
static uint8_t s_ident_base, s_ident_delta;
static float s_ident_battery;
static uint32_t s_ident_late;
static const char *s_ident_kind = "ident";
static uint32_t s_ident_pre_ms, s_ident_pulse_ms, s_ident_rest_ms;
static float s_ident_bias[3], s_ident_damp[3];
static float s_ident_yaw_step;

static const uint32_t ATT_BLOCK = 5;
static const float ATT_GROUND_GAIN_PER_S = 2.0f;
static const float ATT_ACCEL_BAND_G = 0.2f;
static const float ATT_UNITS_PER_G = 4096.0f;
static const float ATT_UNITS_PER_DEG = 100.0f;
static const long ATT_DEFAULT_GAIN_HUNDREDTHS = 30;
static const long ATT_MAX_GAIN_HUNDREDTHS = 500;
static const size_t ATT_SAMPLES = 5500 / ATT_BLOCK + 1;
static const size_t ATT_CHUNK = 12;
static const size_t ATT_WIDTH = 20;
static const float ATT_UNITS_PER_M = 1000.0f;
static const uint32_t ATT_STILL_MAX_MS = 20000;
static const float ATT_STILL_DPS = 1.5f;
static const uint32_t ATT_CUE_MS = 200;
static const long ATT_CUE_MAX_DUTY = 30;
static const uint8_t ATT_CUE_MOTOR = 0;

struct AttitudeSample {
    int16_t accel[3];
    int16_t angle[2];
    int16_t height;
    int16_t position[2];
    int16_t position_age_ms;
    int16_t estimate[2];
    int16_t speed[2];
    int16_t lean[2];
    int16_t climb[4];
    int16_t supply_mv;
};

struct Attitude {
    float up[3];
    float weight;
    float load;
    float sum[3];
    uint32_t summed, steps;
};

static AttitudeSample s_att[ATT_SAMPLES];
static size_t s_att_count;
static float s_att_stand[2], s_att_after[2], s_att_gain, s_att_weight, s_att_floor_m;
static bool s_att_cut;
static std::atomic<int32_t> s_position_x_mm{0}, s_position_y_mm{0}, s_position_gap_mm{-1};
static std::atomic<int64_t> s_position_at_us{0};
static std::atomic<uint32_t> s_position_count{0};
static float s_position_loop, s_position_lean, s_probe_deg, s_height_m, s_height_duty, s_height_ramp, s_height_reached_m;
static uint32_t s_position_refused;
static bool s_position_known;
static float s_position_moved[2];

static void up_normalise(float up[3]) {
    const float norm = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    if (norm > 0.0f) {
        for (int i = 0; i < 3; i++) {
            up[i] /= norm;
        }
    }
}

static void up_angles(const float up[3], float *roll_deg, float *pitch_deg) {
    *roll_deg = atan2f(up[1], up[2]) * 180.0f / (float)M_PI;
    *pitch_deg = -atan2f(up[0], up[2]) * 180.0f / (float)M_PI;
}

static void up_turn(float up[3], const float rate_dps[3]) {
    const float k = (float)M_PI / 180.0f * IDENT_STEP_MS / 1000.0f;
    const float w[3] = {rate_dps[0] * k, rate_dps[1] * k, rate_dps[2] * k};
    const float turned[3] = {up[0] + up[1] * w[2] - up[2] * w[1], up[1] + up[2] * w[0] - up[0] * w[2],
                             up[2] + up[0] * w[1] - up[1] * w[0]};
    for (int i = 0; i < 3; i++) {
        up[i] = turned[i];
    }
    up_normalise(up);
}

static void attitude_start(Attitude *attitude, const float up[3], float weight_g) {
    *attitude = {};
    attitude->weight = weight_g;
    s_att_weight = weight_g;
    s_att_floor_m = baro_altitude_m();
    for (int i = 0; i < 3; i++) {
        attitude->up[i] = up[i];
    }
}

static void attitude_step(Attitude *attitude, const float rate_dps[3], const float *accel_g, float gain_per_s) {
    up_turn(attitude->up, rate_dps);
    if (accel_g != nullptr) {
        for (int i = 0; i < 3; i++) {
            attitude->sum[i] += accel_g[i];
        }
        attitude->summed++;
    }
    if (++attitude->steps < ATT_BLOCK) {
        return;
    }
    float mean[3] = {0, 0, 0};
    if (attitude->summed > 0) {
        for (int i = 0; i < 3; i++) {
            mean[i] = attitude->sum[i] / attitude->summed;
        }
        const float norm = sqrtf(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);
        attitude->load = norm / attitude->weight;
        if (fabsf(attitude->load - 1.0f) <= ATT_ACCEL_BAND_G) {
            const float blend = gain_per_s * ATT_BLOCK * IDENT_STEP_MS / 1000.0f;
            for (int i = 0; i < 3; i++) {
                attitude->up[i] += blend * (mean[i] / norm - attitude->up[i]);
            }
            up_normalise(attitude->up);
        }
    }
    if (s_att_count < ATT_SAMPLES) {
        AttitudeSample &sample = s_att[s_att_count++];
        float roll, pitch;
        up_angles(attitude->up, &roll, &pitch);
        for (int i = 0; i < 3; i++) {
            sample.accel[i] = (int16_t)lroundf(fmaxf(-7.9f, fminf(7.9f, mean[i])) * ATT_UNITS_PER_G);
        }
        sample.angle[0] = (int16_t)lroundf(roll * ATT_UNITS_PER_DEG);
        sample.angle[1] = (int16_t)lroundf(pitch * ATT_UNITS_PER_DEG);
        sample.height = (int16_t)lroundf(
            fmaxf(-30.0f, fminf(30.0f, baro_altitude_m() - s_att_floor_m)) * ATT_UNITS_PER_M);
        const int64_t position_at_us = s_position_at_us;
        const int64_t age_ms = (esp_timer_get_time() - position_at_us) / 1000;
        sample.position[0] = (int16_t)fmaxf(-32000.0f, fminf(32000.0f, (float)s_position_x_mm.load()));
        sample.position[1] = (int16_t)fmaxf(-32000.0f, fminf(32000.0f, (float)s_position_y_mm.load()));
        sample.position_age_ms = position_at_us == 0 ? -1 : (int16_t)(age_ms > 30000 ? 30000 : age_ms);
        sample.estimate[0] = sample.estimate[1] = 0;
        sample.speed[0] = sample.speed[1] = 0;
        sample.lean[0] = sample.lean[1] = 0;
        sample.climb[0] = sample.climb[1] = sample.climb[2] = sample.climb[3] = 0;
    }
    attitude->sum[0] = attitude->sum[1] = attitude->sum[2] = 0;
    attitude->summed = attitude->steps = 0;
}

static const long QUIET_DEFAULT_S = 60;
static const long QUIET_MAX_S = 300;

static const float POS_GRAVITY_MPS2 = 9.81f;
static const float POS_DEG_PER_RAD = 57.29578f;
static const float POS_NOISE_PUSH = 0.01f;
static const float POS_NOISE_BIAS = 0.003f;
static const float POS_NOISE_ANCHORS_M = 0.15f;
static const float POS_START_PLACE_M = 0.03f;
static const float POS_START_SPEED_MPS = 0.3f;
static const float POS_START_BIAS_MPS2 = 0.5f;
static const float POS_DELAY_S = 0.06f;
static const float POS_MAX_JUMP_M = 0.3f;
static const int64_t POS_SEAT_US = 1000000;
static const int POS_SEAT_COUNT = 6;
static const float POS_SEAT_MIN_M = 0.25f;
static const float POS_SEAT_SPREAD_M = 0.20f;
static const float POS_MAX_BIAS_MPS2 = 0.7f;
static const float POS_MAX_BIAS_LEAN_DEG = 3.0f;
static const long POS_DEFAULT_LEAN_TENTHS = 20;
static const long POS_MAX_LEAN_TENTHS = 40;
static const float POS_MAX_AWAY_M = 0.8f;
static const float POS_DAMPING = 0.8f;
static const float POS_GROUND_BLEND = 0.1f;
static const int64_t POS_STALE_US = 300000;
static const long POS_MAX_LOOP_HUNDREDTHS = 300;
static const float ALT_NOISE_PUSH = 0.5f;
static const float ALT_NOISE_BIAS = 0.5f;
static const float ALT_NOISE_ANCHORS_M = 0.06f;
static const float ALT_START_HEIGHT_M = 0.02f;
static const float ALT_START_SPEED_MPS = 0.1f;
static const float ALT_START_BIAS_MPS2 = 1.0f;
static const float ALT_MAX_BIAS_MPS2 = 4.0f;
static const float ALT_MAX_JUMP_M = 0.15f;
static const float ALT_LOOP_RAD_S = 2.0f;
static const float ALT_DAMPING = 1.0f;
static const float ALT_INTEGRAL = 3.0f;
static const float ALT_CLIMB_MPS = 0.10f;
static const float ALT_SINK_MPS = 0.15f;
static const float ALT_LAND_M = 0.03f;
static const uint32_t ALT_LAND_MS = 300;
static const float ALT_MAX_DOWN_DUTY = 10.0f;
static const float ALT_MAX_OVER_M = 0.20f;
static const float ALT_RAMP_UNTIL_M = 0.12f;
static const long ALT_MAX_RAMP_TENTHS = 100;
static const long ALT_MAX_CM = 40;
static const long ALT_MAX_DUTY = 20;
static const float ALT_UNITS_PER_DUTY = 100.0f;
static const long HOP_MAX_PROBE_TENTHS = 60;
static const uint32_t HOP_PROBE_LEAD_MS = 300;
static const uint32_t HOP_PROBE_STEP_MS = 450;
static const uint32_t HOP_PROBE_STEPS = 5;
static const float HOP_PROBE_SIGNS[4] = {1.0f, -1.0f, -1.0f, 1.0f};

struct PositionHold {
    bool known, flying;
    uint32_t seen, refused, found_again, reseated, ringed;
    int64_t fresh_us, free_us;
    float ground[2], target[2], position[2], speed[2], bias[2], lean[2], leaned, away;
    float dead[2], dead_speed[2], ring[POS_SEAT_COUNT][2], moved[2];
    float cov[2][3][3];
};

static void position_unsure(float cov[3][3]) {
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            cov[i][j] = 0;
        }
    }
    cov[0][0] = POS_START_PLACE_M * POS_START_PLACE_M;
    cov[1][1] = POS_START_SPEED_MPS * POS_START_SPEED_MPS;
    cov[2][2] = POS_START_BIAS_MPS2 * POS_START_BIAS_MPS2;
}

static void position_predict(float cov[3][3], float dt, float noise_push, float noise_bias) {
    const float half = 0.5f * dt * dt;
    float moved[3][3];
    for (int j = 0; j < 3; j++) {
        moved[0][j] = cov[0][j] + dt * cov[1][j] + half * cov[2][j];
        moved[1][j] = cov[1][j] + dt * cov[2][j];
        moved[2][j] = cov[2][j];
    }
    for (int i = 0; i < 3; i++) {
        cov[i][0] = moved[i][0] + dt * moved[i][1] + half * moved[i][2];
        cov[i][1] = moved[i][1] + dt * moved[i][2];
        cov[i][2] = moved[i][2];
    }
    cov[0][0] += noise_push * dt * dt * dt / 3.0f;
    cov[0][1] += noise_push * dt * dt / 2.0f;
    cov[1][0] += noise_push * dt * dt / 2.0f;
    cov[1][1] += noise_push * dt;
    cov[2][2] += noise_bias * dt;
}

static void position_correct(float cov[3][3], float error, float change[3], float noise_m) {
    float seen[3];
    for (int i = 0; i < 3; i++) {
        seen[i] = cov[i][0] - POS_DELAY_S * cov[i][1];
    }
    const float spread = seen[0] - POS_DELAY_S * seen[1] + noise_m * noise_m;
    for (int i = 0; i < 3; i++) {
        change[i] = seen[i] / spread * error;
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            cov[i][j] -= seen[i] / spread * seen[j];
        }
    }
}

static void position_start(PositionHold *hold) {
    *hold = {};
    hold->seen = s_position_count;
}

static void position_step(PositionHold *hold, bool free, const float angle_deg[2], const float level_deg[2], float dt,
                          float loop_rad_s, float max_lean_deg, AttitudeSample *sample) {
    const uint32_t count = s_position_count;
    const bool fresh = count != hold->seen;
    hold->seen = count;
    const float measured[2] = {s_position_x_mm.load() / 1000.0f, s_position_y_mm.load() / 1000.0f};
    const int64_t now = esp_timer_get_time();
    hold->lean[0] = hold->lean[1] = 0;
    const float tilt_deg[2] = {angle_deg[1] - level_deg[1], -(angle_deg[0] - level_deg[0])};
    if (!hold->flying) {
        if (fresh) {
            for (int k = 0; k < 2; k++) {
                hold->ground[k] = hold->known ? hold->ground[k] + POS_GROUND_BLEND * (measured[k] - hold->ground[k])
                                              : measured[k];
            }
            hold->known = true;
        }
        for (int k = 0; k < 2; k++) {
            hold->position[k] = hold->target[k] = hold->ground[k];
        }
        if (free && hold->known) {
            hold->flying = true;
            hold->fresh_us = now;
            hold->free_us = now;
            position_unsure(hold->cov[0]);
            position_unsure(hold->cov[1]);
        }
    } else {
        for (int k = 0; k < 2; k++) {
            const float lean_push = POS_GRAVITY_MPS2 * tilt_deg[k] / POS_DEG_PER_RAD;
            const float push = lean_push + hold->bias[k];
            hold->position[k] += hold->speed[k] * dt + 0.5f * push * dt * dt;
            hold->speed[k] += push * dt;
            hold->dead[k] += hold->dead_speed[k] * dt + 0.5f * lean_push * dt * dt;
            hold->dead_speed[k] += lean_push * dt;
            position_predict(hold->cov[k], dt, POS_NOISE_PUSH, POS_NOISE_BIAS);
        }
        if (fresh && now - hold->free_us <= POS_SEAT_US) {
            float *slot = hold->ring[hold->ringed % POS_SEAT_COUNT];
            for (int k = 0; k < 2; k++) {
                slot[k] = measured[k] - hold->ground[k] - hold->dead[k];
            }
            hold->ringed++;
            if (hold->ringed >= (uint32_t)POS_SEAT_COUNT) {
                float mean[2] = {0, 0}, spread = 0;
                for (int k = 0; k < 2; k++) {
                    float low = hold->ring[0][k], high = hold->ring[0][k];
                    for (int i = 0; i < POS_SEAT_COUNT; i++) {
                        mean[k] += hold->ring[i][k] / POS_SEAT_COUNT;
                        low = fminf(low, hold->ring[i][k]);
                        high = fmaxf(high, hold->ring[i][k]);
                    }
                    spread = fmaxf(spread, high - low);
                }
                if (sqrtf(mean[0] * mean[0] + mean[1] * mean[1]) > POS_SEAT_MIN_M && spread < POS_SEAT_SPREAD_M) {
                    for (int k = 0; k < 2; k++) {
                        hold->ground[k] += mean[k];
                        hold->moved[k] += mean[k];
                        hold->target[k] = hold->ground[k];
                        hold->position[k] = hold->ground[k] + hold->dead[k];
                        hold->speed[k] = hold->dead_speed[k];
                        hold->bias[k] = 0;
                        position_unsure(hold->cov[k]);
                    }
                    hold->fresh_us = now;
                    hold->reseated++;
                    hold->ringed = 0;
                }
            }
        }
        if (fresh && now - hold->fresh_us >= POS_STALE_US) {
            for (int k = 0; k < 2; k++) {
                hold->position[k] = measured[k] + hold->speed[k] * POS_DELAY_S;
                hold->bias[k] = 0;
                position_unsure(hold->cov[k]);
            }
            hold->fresh_us = now;
            hold->found_again++;
        } else if (fresh) {
            float error[2];
            bool believed = true;
            for (int k = 0; k < 2; k++) {
                error[k] = measured[k] - (hold->position[k] - hold->speed[k] * POS_DELAY_S);
                believed = believed && fabsf(error[k]) <= POS_MAX_JUMP_M;
            }
            if (believed) {
                for (int k = 0; k < 2; k++) {
                    float change[3];
                    position_correct(hold->cov[k], error[k], change, POS_NOISE_ANCHORS_M);
                    hold->position[k] += change[0];
                    hold->speed[k] += change[1];
                    hold->bias[k] = fmaxf(-POS_MAX_BIAS_MPS2, fminf(POS_MAX_BIAS_MPS2, hold->bias[k] + change[2]));
                }
                hold->fresh_us = now;
            } else {
                hold->refused++;
            }
        }
        const float off[2] = {hold->position[0] - hold->target[0], hold->position[1] - hold->target[1]};
        hold->away = sqrtf(off[0] * off[0] + off[1] * off[1]);
        if (loop_rad_s > 0 && now - hold->fresh_us < POS_STALE_US) {
            float wanted_deg[2];
            for (int k = 0; k < 2; k++) {
                const float back = -loop_rad_s * loop_rad_s * off[k] - 2.0f * POS_DAMPING * loop_rad_s * hold->speed[k];
                const float against = -hold->bias[k] / POS_GRAVITY_MPS2 * POS_DEG_PER_RAD;
                wanted_deg[k] = fmaxf(-max_lean_deg, fminf(max_lean_deg, back / POS_GRAVITY_MPS2 * POS_DEG_PER_RAD)) +
                                fmaxf(-POS_MAX_BIAS_LEAN_DEG, fminf(POS_MAX_BIAS_LEAN_DEG, against));
            }
            hold->lean[0] = -wanted_deg[1];
            hold->lean[1] = wanted_deg[0];
            hold->leaned = fmaxf(hold->leaned, fmaxf(fabsf(hold->lean[0]), fabsf(hold->lean[1])));
        }
    }
    if (sample != nullptr) {
        for (int k = 0; k < 2; k++) {
            sample->estimate[k] = (int16_t)fmaxf(-32000.0f, fminf(32000.0f, hold->position[k] * 1000.0f));
            sample->speed[k] = (int16_t)fmaxf(-32000.0f, fminf(32000.0f, hold->speed[k] * 1000.0f));
            sample->lean[k] = (int16_t)lroundf(hold->lean[k] * ATT_UNITS_PER_DEG);
        }
    }
}

struct HeightHold {
    bool known, flying, holding, lost;
    uint32_t seen, refused;
    int64_t fresh_us;
    float ground, measured, height, speed, bias, aim, integral, extra, ramped, highest;
    float cov[3][3];
};

static void height_start(HeightHold *hold) {
    *hold = {};
    hold->seen = s_position_count;
}

static void height_step(HeightHold *hold, bool free, bool at_top, bool coming_down, float dt, float target_m,
                        float push_per_duty, float max_up_duty, float ramp_per_s, AttitudeSample *sample) {
    const uint32_t count = s_position_count;
    const int32_t gap_mm = s_position_gap_mm.load();
    const bool fresh = count != hold->seen && gap_mm >= 0;
    hold->seen = count;
    const float gap = gap_mm / 1000.0f;
    const int64_t now = esp_timer_get_time();
    if (!hold->flying) {
        if (fresh) {
            hold->ground = hold->known ? hold->ground + POS_GROUND_BLEND * (gap - hold->ground) : gap;
            hold->known = true;
        }
        if (free && hold->known) {
            hold->flying = true;
            hold->fresh_us = now;
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    hold->cov[i][j] = 0;
                }
            }
            hold->cov[0][0] = ALT_START_HEIGHT_M * ALT_START_HEIGHT_M;
            hold->cov[1][1] = ALT_START_SPEED_MPS * ALT_START_SPEED_MPS;
            hold->cov[2][2] = ALT_START_BIAS_MPS2 * ALT_START_BIAS_MPS2;
        }
    } else {
        const float push = push_per_duty * hold->extra + hold->bias;
        hold->height += hold->speed * dt + 0.5f * push * dt * dt;
        hold->speed += push * dt;
        position_predict(hold->cov, dt, ALT_NOISE_PUSH, ALT_NOISE_BIAS);
        if (fresh) {
            hold->measured = hold->ground - gap;
            const float seen = hold->measured - (hold->height - hold->speed * POS_DELAY_S);
            const float error = fmaxf(-ALT_MAX_JUMP_M, fminf(ALT_MAX_JUMP_M, seen));
            float change[3];
            position_correct(hold->cov, error, change, ALT_NOISE_ANCHORS_M);
            hold->height += change[0];
            hold->speed += change[1];
            hold->bias = fmaxf(-ALT_MAX_BIAS_MPS2, fminf(ALT_MAX_BIAS_MPS2, hold->bias + change[2]));
            hold->fresh_us = now;
            hold->refused += error != seen ? 1 : 0;
        }
        hold->highest = fmaxf(hold->highest, hold->height);
        hold->extra = 0;
        if (target_m > 0 && ramp_per_s > 0) {
            hold->lost = hold->lost || now - hold->fresh_us >= POS_STALE_US;
            if (at_top) {
                if (hold->height < ALT_RAMP_UNTIL_M) {
                    hold->ramped = fminf(max_up_duty, hold->ramped + ramp_per_s * dt);
                }
                hold->extra = hold->ramped;
            }
        } else if (target_m > 0 && at_top && now - hold->fresh_us < POS_STALE_US) {
            if (!hold->holding) {
                hold->holding = true;
                hold->aim = fmaxf(0.0f, hold->height);
                hold->integral = 0;
            }
            float rate = 0;
            if (coming_down) {
                rate = hold->aim > ALT_LAND_M ? -ALT_SINK_MPS : 0.0f;
                hold->aim = fmaxf(ALT_LAND_M, hold->aim - ALT_SINK_MPS * dt);
            } else {
                rate = hold->aim < target_m ? ALT_CLIMB_MPS : 0.0f;
                hold->aim = fminf(target_m, hold->aim + ALT_CLIMB_MPS * dt);
            }
            const float low = hold->aim - hold->height;
            const float wanted = (ALT_LOOP_RAD_S * ALT_LOOP_RAD_S * low -
                                  2.0f * ALT_DAMPING * ALT_LOOP_RAD_S * (hold->speed - rate) - hold->bias +
                                  hold->integral) / push_per_duty;
            hold->extra = fmaxf(-ALT_MAX_DOWN_DUTY, fminf(max_up_duty, wanted));
            if (wanted == hold->extra || (wanted > hold->extra) != (low > 0)) {
                hold->integral += ALT_INTEGRAL * low * dt;
            }
        }
    }
    if (sample != nullptr) {
        sample->climb[0] = (int16_t)fmaxf(-32000.0f, fminf(32000.0f, hold->measured * 1000.0f));
        sample->climb[1] = (int16_t)fmaxf(-32000.0f, fminf(32000.0f, hold->height * 1000.0f));
        sample->climb[2] = (int16_t)fmaxf(-32000.0f, fminf(32000.0f, hold->speed * 1000.0f));
        sample->climb[3] = (int16_t)lroundf(hold->extra * ALT_UNITS_PER_DUTY);
    }
}

static const uint32_t HANG_CALM_MAX_MS = 10000;
static const uint32_t HANG_CALM_HOLD_MS = 400;
static const float HANG_CALM_DPS = 15.0f;

static bool wait_calm(const char **why, uint32_t *waited_ms, float *left_dps) {
    const int64_t start = esp_timer_get_time();
    int64_t calm_since = 0;
    *left_dps = 0;
    for (;;) {
        if (!keep_running(why)) {
            return false;
        }
        const int64_t now = esp_timer_get_time();
        float g[3], a[3];
        if (imu_read(g, a)) {
            *left_dps = fmaxf(fabsf(g[0]), fmaxf(fabsf(g[1]), fabsf(g[2])));
            if (*left_dps > HANG_CALM_DPS) {
                calm_since = 0;
            } else if (calm_since == 0) {
                calm_since = now;
            }
        }
        *waited_ms = (uint32_t)((now - start) / 1000);
        if ((calm_since != 0 && now - calm_since >= (int64_t)HANG_CALM_HOLD_MS * 1000) ||
            *waited_ms >= HANG_CALM_MAX_MS) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

static bool hanging_bias(float bias[3], float *rms_dps, const char **why) {
    double sum[3] = {};
    double squares = 0;
    uint32_t count = 0;
    const int64_t until = esp_timer_get_time() + (int64_t)IDENT_BIAS_MS * 1000;
    while (esp_timer_get_time() < until) {
        if (!keep_running(why)) {
            return false;
        }
        float g[3], a[3];
        if (imu_read(g, a)) {
            for (int i = 0; i < 3; i++) {
                sum[i] += g[i];
                squares += (double)g[i] * g[i];
            }
            count++;
        }
        vTaskDelay(pdMS_TO_TICKS(IDENT_STEP_MS));
    }
    if (count == 0) {
        *why = "the IMU does not answer";
        return false;
    }
    double mean_squares = 0;
    for (int i = 0; i < 3; i++) {
        bias[i] = (float)(sum[i] / count);
        mean_squares += (double)bias[i] * bias[i];
    }
    *rms_dps = sqrtf(fmaxf(0.0f, (float)(squares / count - mean_squares)));
    return true;
}

static void ident_dump(void) {
    if (s_ident_count == 0) {
        ESP_LOGW(TAG, "ident: nothing recorded yet");
        return;
    }
    cJSON *info = cJSON_CreateObject();
    cJSON_AddNumberToObject(info, "samples", s_ident_count);
    cJSON_AddNumberToObject(info, "rate_hz", IDENT_RATE_HZ);
    cJSON_AddNumberToObject(info, "units_per_dps", IDENT_UNITS_PER_DPS);
    cJSON_AddNumberToObject(info, "base", s_ident_base);
    cJSON_AddNumberToObject(info, "delta", s_ident_delta);
    cJSON_AddStringToObject(info, "kind", s_ident_kind);
    cJSON_AddNumberToObject(info, "pre_ms", s_ident_pre_ms);
    cJSON_AddNumberToObject(info, "pulse_ms", s_ident_pulse_ms);
    cJSON_AddNumberToObject(info, "rest_ms", s_ident_rest_ms);
    cJSON_AddNumberToObject(info, "battery", s_ident_battery);
    cJSON_AddNumberToObject(info, "late", s_ident_late);
    cJSON_AddNumberToObject(info, "width", IDENT_WIDTH);
    cJSON_AddItemToObject(info, "bias", cJSON_CreateFloatArray(s_ident_bias, 3));
    cJSON_AddItemToObject(info, "damp", cJSON_CreateFloatArray(s_ident_damp, 3));
    cJSON_AddNumberToObject(info, "yaw_step", s_ident_yaw_step);
    cJSON_AddNumberToObject(info, "attitude", s_att_count);
    if (s_att_count > 0) {
        cJSON_AddNumberToObject(info, "attitude_every", ATT_BLOCK);
        cJSON_AddNumberToObject(info, "attitude_width", ATT_WIDTH);
        cJSON_AddNumberToObject(info, "units_per_g", ATT_UNITS_PER_G);
        cJSON_AddNumberToObject(info, "units_per_deg", ATT_UNITS_PER_DEG);
        cJSON_AddNumberToObject(info, "accel_band_g", ATT_ACCEL_BAND_G);
        cJSON_AddNumberToObject(info, "weight_g", s_att_weight);
        cJSON_AddNumberToObject(info, "units_per_m", ATT_UNITS_PER_M);
        cJSON_AddBoolToObject(info, "baro", baro_ready());
        cJSON_AddNumberToObject(info, "ground_gain", ATT_GROUND_GAIN_PER_S);
        cJSON_AddNumberToObject(info, "flight_gain", s_att_gain);
        cJSON_AddItemToObject(info, "stand", cJSON_CreateFloatArray(s_att_stand, 2));
        cJSON_AddItemToObject(info, "stand_after", cJSON_CreateFloatArray(s_att_after, 2));
        cJSON_AddBoolToObject(info, "cut", s_att_cut);
        cJSON_AddNumberToObject(info, "position_loop", s_position_loop);
        cJSON_AddNumberToObject(info, "position_refused", s_position_refused);
        cJSON_AddBoolToObject(info, "position_known", s_position_known);
        cJSON_AddItemToObject(info, "position_moved", cJSON_CreateFloatArray(s_position_moved, 2));
        cJSON_AddNumberToObject(info, "position_max_lean", s_position_lean);
        cJSON_AddNumberToObject(info, "probe_deg", s_probe_deg);
        cJSON_AddNumberToObject(info, "probe_lead_ms", HOP_PROBE_LEAD_MS);
        cJSON_AddNumberToObject(info, "probe_step_ms", HOP_PROBE_STEP_MS);
        cJSON_AddNumberToObject(info, "position_capture_ms", 0);
        cJSON_AddNumberToObject(info, "height_cm", s_height_m * 100.0f);
        cJSON_AddNumberToObject(info, "height_duty", s_height_duty);
        cJSON_AddNumberToObject(info, "height_ramp", s_height_ramp);
        cJSON_AddNumberToObject(info, "height_reached_cm", s_height_reached_m * 100.0f);
        cJSON_AddNumberToObject(info, "units_per_duty", ALT_UNITS_PER_DUTY);
    }
    link_send("ident_info", info);

    for (size_t start = 0; start < s_ident_count; start += IDENT_CHUNK) {
        const size_t n = s_ident_count - start < IDENT_CHUNK ? s_ident_count - start : IDENT_CHUNK;
        int flat[IDENT_CHUNK * IDENT_WIDTH];
        for (size_t i = 0; i < n; i++) {
            const IdentSample &sample = s_ident[start + i];
            int *numbers = &flat[IDENT_WIDTH * i];
            numbers[0] = sample.gyro[0];
            numbers[1] = sample.gyro[1];
            numbers[2] = sample.gyro[2];
            numbers[3] = sample.phase;
            for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
                numbers[4 + m] = sample.duty[m];
            }
        }
        cJSON *chunk = cJSON_CreateObject();
        cJSON_AddNumberToObject(chunk, "i", start);
        cJSON_AddItemToObject(chunk, "g", cJSON_CreateIntArray(flat, (int)(n * IDENT_WIDTH)));
        link_send("ident", chunk);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    for (size_t start = 0; start < s_att_count; start += ATT_CHUNK) {
        const size_t n = s_att_count - start < ATT_CHUNK ? s_att_count - start : ATT_CHUNK;
        int flat[ATT_CHUNK * ATT_WIDTH];
        for (size_t i = 0; i < n; i++) {
            const AttitudeSample &sample = s_att[start + i];
            int *numbers = &flat[ATT_WIDTH * i];
            numbers[0] = sample.accel[0];
            numbers[1] = sample.accel[1];
            numbers[2] = sample.accel[2];
            numbers[3] = sample.angle[0];
            numbers[4] = sample.angle[1];
            numbers[5] = sample.height;
            numbers[6] = sample.position[0];
            numbers[7] = sample.position[1];
            numbers[8] = sample.position_age_ms;
            numbers[9] = sample.estimate[0];
            numbers[10] = sample.estimate[1];
            numbers[11] = sample.speed[0];
            numbers[12] = sample.speed[1];
            numbers[13] = sample.lean[0];
            numbers[14] = sample.lean[1];
            numbers[15] = sample.climb[0];
            numbers[16] = sample.climb[1];
            numbers[17] = sample.climb[2];
            numbers[18] = sample.climb[3];
            numbers[19] = sample.supply_mv;
        }
        cJSON *chunk = cJSON_CreateObject();
        cJSON_AddNumberToObject(chunk, "i", start);
        cJSON_AddItemToObject(chunk, "a", cJSON_CreateIntArray(flat, (int)(n * ATT_WIDTH)));
        link_send("ident_attitude", chunk);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    ESP_LOGI(TAG, "%s: %u samples sent", s_ident_kind, (unsigned)s_ident_count);
}

static void ident(uint8_t base, uint8_t delta, long damp_percent) {
    if (base > IDENT_MAX_BASE) {
        base = IDENT_MAX_BASE;
    }
    if (delta > IDENT_MAX_DELTA) {
        delta = IDENT_MAX_DELTA;
    }
    if (delta > base) {
        delta = base;
    }
    const bool dry = base == 0;
    float volts = battery_read_volts();
    if (!dry && !supply_ok("ident", &volts)) {
        return;
    }
    if (!imu_init()) {
        ESP_LOGW(TAG, "ident: refused, the IMU is not ready");
        return;
    }
    ESP_LOGI(TAG, "ident: base %u, delta %u (motors %u..%u/255, %.2f to %.2f V average), damper at %ld %%, "
                  "%u rounds, %.1f s%s",
             base, delta, base - delta, base + delta, volts * (base - delta) / 255.0f,
             volts * (base + delta) / 255.0f, dry ? 0 : damp_percent, (unsigned)IDENT_ROUNDS,
             IDENT_SAMPLES * IDENT_STEP_MS / 1000.0f, dry ? " (motors off)" : "");

    s_ident_count = 0;
    s_att_count = 0;
    s_ident_kind = "ident";
    s_ident_yaw_step = 0;
    s_ident_pre_ms = 0;
    s_ident_pulse_ms = IDENT_PULSE_MS;
    s_ident_rest_ms = IDENT_REST_MEAN_MS;
    s_ident_base = base;
    s_ident_delta = delta;
    s_ident_battery = volts;
    s_ident_late = 0;
    for (int i = 0; i < 3; i++) {
        s_ident_bias[i] = 0;
        s_ident_damp[i] = dry ? 0.0f : IDENT_DAMP[i] * damp_percent / 100.0f;
    }

    const char *why = nullptr;
    uint32_t waited_ms;
    float left_dps, still_rms;
    if (!wait_calm(&why, &waited_ms, &left_dps) || !hanging_bias(s_ident_bias, &still_rms, &why)) {
        ESP_LOGW(TAG, "ident: STOPPED before the motors started, %s", why);
        return;
    }
    ESP_LOGI(TAG, "ident: hanging still after %lu ms, gyro bias %+.2f %+.2f %+.2f deg/s, moving %.2f deg/s rms",
             (unsigned long)waited_ms, s_ident_bias[0], s_ident_bias[1], s_ident_bias[2], still_rms);

    int16_t last[3] = {0, 0, 0};
    float rate[3] = {0, 0, 0};
    uint8_t applied[MOTOR_COUNT] = {0, 0, 0, 0};
    uint32_t slot = 0, slot_start_ms = IDENT_RAMP_MS + IDENT_SETTLE_MS;
    float pushed = 0;
    float heading = 0;
    float held = 0;
    const long by_volts = (long)(IDENT_MAX_MOTOR_VOLTS / volts * 255.0f);
    const long max_duty = dry ? 0 : by_volts < IDENT_MAX_DUTY ? by_volts : IDENT_MAX_DUTY;

    const UBaseType_t priority = uxTaskPriorityGet(nullptr);
    vTaskPrioritySet(nullptr, IDENT_PRIORITY);
    TickType_t wake = xTaskGetTickCount();
    for (size_t n = 0; n < IDENT_SAMPLES; n++) {
        const TickType_t before = xTaskGetTickCount();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IDENT_STEP_MS));
        if (xTaskGetTickCount() - before > pdMS_TO_TICKS(IDENT_STEP_MS) + 1) {
            s_ident_late++;
        }
        if (!keep_running(&why)) {
            break;
        }

        uint8_t phase = 0;
        float g[3], a[3];
        if (imu_read(g, a)) {
            for (int i = 0; i < 3; i++) {
                last[i] = (int16_t)lroundf(fmaxf(-1600.0f, fminf(1600.0f, g[i])) * IDENT_UNITS_PER_DPS);
                rate[i] = g[i] - s_ident_bias[i];
            }
            if (fabsf(g[0]) > IDENT_MAX_RATE_DPS || fabsf(g[1]) > IDENT_MAX_RATE_DPS ||
                fabsf(g[2]) > IDENT_MAX_RATE_DPS) {
                why = "turning too fast";
            }
        } else {
            phase |= IDENT_MISSED;
        }

        const uint32_t t = n * IDENT_STEP_MS;
        int wanted[MOTOR_COUNT];
        bool damping = !dry;
        if (t < IDENT_RAMP_MS) {
            for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
                wanted[m] = (int)(base * t / IDENT_RAMP_MS);
            }
            damping = false;
            phase |= IDENT_RAMPING;
        } else {
            for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
                wanted[m] = base;
            }
            if (t >= IDENT_RAMP_MS + IDENT_SETTLE_MS) {
                uint8_t motor = slot % MOTOR_COUNT;
                uint32_t rest_ms = IDENT_REST_MS[(slot / MOTOR_COUNT + motor) % MOTOR_COUNT];
                if (t - slot_start_ms >= 2 * IDENT_PULSE_MS + rest_ms) {
                    slot_start_ms += 2 * IDENT_PULSE_MS + rest_ms;
                    slot++;
                    motor = slot % MOTOR_COUNT;
                }
                const uint32_t in_slot = t - slot_start_ms;
                if (in_slot < IDENT_PULSE_MS) {
                    wanted[motor] = base + delta;
                    phase |= IDENT_STATE_PLUS;
                } else if (in_slot < 2 * IDENT_PULSE_MS) {
                    wanted[motor] = base - delta;
                    phase |= IDENT_STATE_MINUS;
                }
                phase |= motor;
            }
        }

        if (damping) {
            heading += rate[2] * (IDENT_STEP_MS / 1000.0f);
            held = fmaxf(-IDENT_YAW_HOLD_MAX_DUTY,
                         fminf(IDENT_YAW_HOLD_MAX_DUTY, IDENT_YAW_HOLD * damp_percent / 100.0f * heading));
        }
        for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
            float correction = 0;
            if (damping) {
                for (int i = 0; i < 3; i++) {
                    correction -= IDENT_SIGN[i][m] * s_ident_damp[i] * rate[i];
                }
                correction -= IDENT_SIGN[2][m] * held;
                correction = fmaxf(-IDENT_DAMP_MAX_DUTY, fminf(IDENT_DAMP_MAX_DUTY, correction));
                pushed = fmaxf(pushed, fabsf(correction));
            }
            const long duty = wanted[m] + lroundf(correction);
            const uint8_t clamped = (uint8_t)(duty < 0 ? 0 : duty > max_duty ? max_duty : duty);
            if (clamped != applied[m]) {
                applied[m] = clamped;
                motors_set(m, clamped);
            }
            s_ident[n].duty[m] = clamped;
        }
        s_ident[n].gyro[0] = last[0];
        s_ident[n].gyro[1] = last[1];
        s_ident[n].gyro[2] = last[2];
        s_ident[n].phase = phase;
        s_ident_count = n + 1;
        if (why != nullptr) {
            break;
        }
    }
    motors_stop();
    vTaskPrioritySet(nullptr, priority);

    if (why != nullptr) {
        ESP_LOGW(TAG, "ident: STOPPED after %u samples, %s", (unsigned)s_ident_count, why);
    } else {
        ESP_LOGI(TAG, "ident: recorded %u samples, %lu late wake-ups, the damper moved a motor by %.0f at most, "
                      "ended %+.0f deg in yaw holding with %+.1f",
                 (unsigned)s_ident_count, (unsigned long)s_ident_late, pushed, heading, held);
    }
    ident_dump();
}

static const uint8_t SPIN_DEFAULT_DUTY = 50;
static const uint32_t SPIN_PRE_MS = 400;
static const uint32_t SPIN_ON_MS = 250;
static const uint32_t SPIN_AFTER_MS = 150;
static const size_t SPIN_SAMPLES_PER_MOTOR = (SPIN_PRE_MS + SPIN_ON_MS + SPIN_AFTER_MS) / IDENT_STEP_MS;

static void spin(uint8_t duty) {
    float volts;
    if (!supply_ok("spin", &volts)) {
        return;
    }
    if (!imu_init()) {
        ESP_LOGW(TAG, "spin: refused, the IMU is not ready");
        return;
    }
    if (duty > PULSE_MAX_DUTY) {
        duty = PULSE_MAX_DUTY;
    }
    ESP_LOGI(TAG, "spin: each motor alone at duty %u/255 (about %.2f V average) for %lu ms", duty,
             volts * duty / 255.0f, (unsigned long)SPIN_ON_MS);

    s_ident_count = 0;
    s_att_count = 0;
    s_ident_kind = "spin";
    s_ident_pre_ms = SPIN_PRE_MS;
    s_ident_pulse_ms = SPIN_ON_MS;
    s_ident_rest_ms = SPIN_AFTER_MS;
    s_ident_base = 0;
    s_ident_delta = duty;
    s_ident_battery = volts;
    s_ident_late = 0;
    for (int i = 0; i < 3; i++) {
        s_ident_bias[i] = 0;
        s_ident_damp[i] = 0;
    }
    const char *why = nullptr;
    const UBaseType_t priority = uxTaskPriorityGet(nullptr);

    for (uint8_t motor = 0; motor < MOTOR_COUNT && why == nullptr; motor++) {
        uint32_t waited_ms;
        float left_dps;
        if (!wait_calm(&why, &waited_ms, &left_dps)) {
            break;
        }
        ESP_LOGI(TAG, "spin: motor %u, after %lu ms of waiting, still moving at %.0f deg/s", motor + 1,
                 (unsigned long)waited_ms, left_dps);

        int16_t last[3] = {0, 0, 0};
        vTaskPrioritySet(nullptr, IDENT_PRIORITY);
        TickType_t wake = xTaskGetTickCount();
        for (size_t n = 0; n < SPIN_SAMPLES_PER_MOTOR; n++) {
            const TickType_t before = xTaskGetTickCount();
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(IDENT_STEP_MS));
            if (xTaskGetTickCount() - before > pdMS_TO_TICKS(IDENT_STEP_MS) + 1) {
                s_ident_late++;
            }
            if (!keep_running(&why)) {
                break;
            }
            const uint32_t t = n * IDENT_STEP_MS;
            uint8_t phase = motor;
            if (t < SPIN_PRE_MS) {
                phase |= IDENT_STATE_REST;
            } else if (t < SPIN_PRE_MS + SPIN_ON_MS) {
                if (t == SPIN_PRE_MS) {
                    motors_set(motor, duty);
                }
                phase |= IDENT_STATE_PLUS;
            } else {
                if (t == SPIN_PRE_MS + SPIN_ON_MS) {
                    motors_set(motor, 0);
                }
                phase |= IDENT_STATE_AFTER;
            }
            float g[3], a[3];
            if (imu_read(g, a)) {
                for (int i = 0; i < 3; i++) {
                    last[i] = (int16_t)lroundf(fmaxf(-1600.0f, fminf(1600.0f, g[i])) * IDENT_UNITS_PER_DPS);
                }
                if (fabsf(g[0]) > IDENT_MAX_RATE_DPS || fabsf(g[1]) > IDENT_MAX_RATE_DPS ||
                    fabsf(g[2]) > IDENT_MAX_RATE_DPS) {
                    why = "turning too fast";
                }
            } else {
                phase |= IDENT_MISSED;
            }
            IdentSample &sample = s_ident[s_ident_count++];
            sample.gyro[0] = last[0];
            sample.gyro[1] = last[1];
            sample.gyro[2] = last[2];
            sample.phase = phase;
            for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
                sample.duty[m] = m == motor && (phase & (3 << 2)) == IDENT_STATE_PLUS ? duty : 0;
            }
            if (why != nullptr) {
                break;
            }
        }
        motors_stop();
        vTaskPrioritySet(nullptr, priority);
    }
    motors_stop();
    vTaskPrioritySet(nullptr, priority);

    if (why != nullptr) {
        ESP_LOGW(TAG, "spin: STOPPED after %u samples, %s", (unsigned)s_ident_count, why);
    } else {
        ESP_LOGI(TAG, "spin: recorded %u samples, %lu late wake-ups", (unsigned)s_ident_count,
                 (unsigned long)s_ident_late);
    }
    ident_dump();
}

static const uint8_t HOLD_DEFAULT_BASE = 45;
static const uint8_t HOLD_DEFAULT_KICK = 15;
static const long HOLD_DEFAULT_YAW_DEG = 20;
static const long HOLD_MAX_YAW_DEG = 45;
static const uint32_t HOLD_SETTLE_MS = 1000;
static const uint32_t HOLD_SLOT_MS = 1000;
static const float HOLD_MAX_CORRECTION = 20.0f;
static const float HOLD_MAX_RATE_WANTED_DPS = 100.0f;
static const float HOLD_MAX_INTEGRAL_DPS2 = 1500.0f;
static const float HOLD_MAX_YAW_INTEGRAL_DPS2 = 500.0f;
static const float HOLD_MAX_YAW_CORRECTION = 10.0f;
static const float HOLD_GYRO_CUTOFF_HZ = 50.0f;
static const float HOLD_MIN_SCALE = 0.3f;
static const float HOLD_MAX_SCALE = 1.5f;
static const float HOLD_MAX_TILT_DEG = 25.0f;
static const uint8_t HOLD_YAW_STEP = 1 << 4;
static const float GAINS_MAX_MIX = 0.2f;
static const float GAINS_MAX_RATE_P = 40.0f;
static const float GAINS_MAX_RATE_I = 200.0f;
static const float GAINS_MAX_RATE_D = 4.0f;
static const float GAINS_MAX_D_FILTER_S = 0.1f;
static const float GAINS_MAX_TRIM = 0.3f;
static const float GAINS_MAX_ANGLE_P = 10.0f;

static bench_gains_t s_gains;
static std::atomic<bool> s_gains_set{false};

struct AttitudeLoop {
    bench_gains_t gains;
    float b0, b1, a1, a2;
    float slope_blend;
    float angle[3];
    float integral[3];
    float smooth[3], slope[3];
    float z1[3], z2[3];
};

static void loop_start(AttitudeLoop *loop) {
    *loop = {};
    loop->gains = s_gains;
    const float k = tanf((float)M_PI * HOLD_GYRO_CUTOFF_HZ / IDENT_RATE_HZ);
    const float norm = 1.0f / (1.0f + (float)M_SQRT2 * k + k * k);
    loop->b0 = k * k * norm;
    loop->b1 = 2.0f * loop->b0;
    loop->a1 = 2.0f * (k * k - 1.0f) * norm;
    loop->a2 = (1.0f - (float)M_SQRT2 * k + k * k) * norm;
    loop->slope_blend = (IDENT_STEP_MS / 1000.0f) / (loop->gains.d_filter_s + IDENT_STEP_MS / 1000.0f);
}

static float loop_scale(const AttitudeLoop *loop, float duty) {
    return fmaxf(HOLD_MIN_SCALE, fminf(HOLD_MAX_SCALE, loop->gains.base / fmaxf(duty, 1.0f)));
}

static void loop_turn(AttitudeLoop *loop, const float rate[3]) {
    for (int i = 0; i < 3; i++) {
        loop->angle[i] += rate[i] * IDENT_STEP_MS / 1000.0f;
    }
}

static void loop_step(AttitudeLoop *loop, const float rate[3], const float target[3], float scale,
                      float correction[MOTOR_COUNT]) {
    const float dt = IDENT_STEP_MS / 1000.0f;
    const bench_gains_t &gains = loop->gains;
    float accel[3];
    for (int i = 0; i < 3; i++) {
        const float before_dps = loop->smooth[i];
        loop->smooth[i] = loop->b0 * rate[i] + loop->z1[i];
        loop->z1[i] = loop->b1 * rate[i] - loop->a1 * loop->smooth[i] + loop->z2[i];
        loop->z2[i] = loop->b0 * rate[i] - loop->a2 * loop->smooth[i];
        loop->slope[i] += ((loop->smooth[i] - before_dps) / dt - loop->slope[i]) * loop->slope_blend;
        const float rate_wanted = fmaxf(-HOLD_MAX_RATE_WANTED_DPS,
                                        fminf(HOLD_MAX_RATE_WANTED_DPS,
                                              gains.angle_p[i] * (target[i] - loop->angle[i])));
        const float error = rate_wanted - loop->smooth[i];
        const float most = i == 2 ? HOLD_MAX_YAW_INTEGRAL_DPS2 : HOLD_MAX_INTEGRAL_DPS2;
        loop->integral[i] = fmaxf(-most, fminf(most, loop->integral[i] + gains.rate_i[i] * error * dt));
        accel[i] = gains.rate_p[i] * error + loop->integral[i] - gains.rate_d[i] * loop->slope[i];
    }
    for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
        const float tilt = (gains.mix[0][m] * accel[0] + gains.mix[1][m] * accel[1]) * scale;
        const float yaw = gains.mix[2][m] * accel[2] * scale;
        correction[m] = tilt + fmaxf(-HOLD_MAX_YAW_CORRECTION, fminf(HOLD_MAX_YAW_CORRECTION, yaw));
    }
}

static void hold(uint8_t base, uint8_t kick, long yaw_step) {
    if (kick > base) {
        kick = base;
    }
    float volts;
    if (!supply_ok("hold", &volts)) {
        return;
    }
    if (!s_gains_set) {
        ESP_LOGW(TAG, "hold: refused, no gains yet (tools/drone.py hold sends them)");
        return;
    }
    if (!imu_init()) {
        ESP_LOGW(TAG, "hold: refused, the IMU is not ready");
        return;
    }
    ESP_LOGI(TAG, "hold: base %u, each motor kicked by %u, then yaw to %+ld deg and back, %.1f s", base, kick,
             yaw_step, IDENT_SAMPLES * IDENT_STEP_MS / 1000.0f);

    s_ident_count = 0;
    s_att_count = 0;
    s_ident_kind = "hold";
    s_ident_pre_ms = 0;
    s_ident_pulse_ms = IDENT_PULSE_MS;
    s_ident_rest_ms = HOLD_SLOT_MS - 2 * IDENT_PULSE_MS;
    s_ident_base = base;
    s_ident_delta = kick;
    s_ident_battery = volts;
    s_ident_late = 0;
    s_ident_yaw_step = (float)yaw_step;
    for (int i = 0; i < 3; i++) {
        s_ident_bias[i] = 0;
        s_ident_damp[i] = 0;
    }

    const char *why = nullptr;
    uint32_t waited_ms;
    float left_dps, still_rms;
    if (!wait_calm(&why, &waited_ms, &left_dps) || !hanging_bias(s_ident_bias, &still_rms, &why)) {
        ESP_LOGW(TAG, "hold: STOPPED before the motors started, %s", why);
        return;
    }
    ESP_LOGI(TAG, "hold: hanging still after %lu ms, gyro bias %+.2f %+.2f %+.2f deg/s, moving %.2f deg/s rms",
             (unsigned long)waited_ms, s_ident_bias[0], s_ident_bias[1], s_ident_bias[2], still_rms);

    const uint32_t first_slot_ms = IDENT_RAMP_MS + HOLD_SETTLE_MS;
    int16_t last[3] = {0, 0, 0};
    float rate[3] = {0, 0, 0};
    AttitudeLoop loop;
    loop_start(&loop);
    const float *angle = loop.angle;
    const float scale = loop_scale(&loop, base);
    float applied[MOTOR_COUNT] = {0, 0, 0, 0};
    float pushed = 0, tilted = 0;
    uint32_t limited = 0;
    const float by_volts = IDENT_MAX_MOTOR_VOLTS / volts * 255.0f;
    const float max_duty = by_volts < IDENT_MAX_DUTY ? by_volts : IDENT_MAX_DUTY;

    const UBaseType_t priority = uxTaskPriorityGet(nullptr);
    vTaskPrioritySet(nullptr, IDENT_PRIORITY);
    TickType_t wake = xTaskGetTickCount();
    for (size_t n = 0; n < IDENT_SAMPLES; n++) {
        const TickType_t before = xTaskGetTickCount();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IDENT_STEP_MS));
        if (xTaskGetTickCount() - before > pdMS_TO_TICKS(IDENT_STEP_MS) + 1) {
            s_ident_late++;
        }
        if (!keep_running(&why)) {
            break;
        }

        uint8_t phase = 0;
        float g[3], a[3];
        if (imu_read(g, a)) {
            for (int i = 0; i < 3; i++) {
                last[i] = (int16_t)lroundf(fmaxf(-1600.0f, fminf(1600.0f, g[i])) * IDENT_UNITS_PER_DPS);
                rate[i] = g[i] - s_ident_bias[i];
            }
            if (fabsf(g[0]) > IDENT_MAX_RATE_DPS || fabsf(g[1]) > IDENT_MAX_RATE_DPS ||
                fabsf(g[2]) > IDENT_MAX_RATE_DPS) {
                why = "turning too fast";
            }
        } else {
            phase |= IDENT_MISSED;
        }

        const uint32_t t = n * IDENT_STEP_MS;
        float wanted[MOTOR_COUNT];
        float target[3] = {0, 0, 0};
        const bool holding = t >= IDENT_RAMP_MS;
        for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
            wanted[m] = holding ? (float)base : (float)base * t / IDENT_RAMP_MS;
        }
        if (!holding) {
            phase |= IDENT_RAMPING;
        } else if (t >= first_slot_ms) {
            const uint32_t slot = (t - first_slot_ms) / HOLD_SLOT_MS;
            const uint32_t in_slot = (t - first_slot_ms) % HOLD_SLOT_MS;
            if (slot < MOTOR_COUNT) {
                if (in_slot < IDENT_PULSE_MS) {
                    wanted[slot] = (float)(base + kick);
                    phase |= IDENT_STATE_PLUS;
                } else if (in_slot < 2 * IDENT_PULSE_MS) {
                    wanted[slot] = (float)(base - kick);
                    phase |= IDENT_STATE_MINUS;
                }
                phase |= (uint8_t)slot;
            } else if (slot == MOTOR_COUNT) {
                target[2] = (float)yaw_step;
                phase |= HOLD_YAW_STEP;
            }
        }

        float corrections[MOTOR_COUNT] = {0, 0, 0, 0};
        if (holding) {
            loop_turn(&loop, rate);
            loop_step(&loop, rate, target, scale, corrections);
            tilted = fmaxf(tilted, fmaxf(fabsf(angle[0]), fabsf(angle[1])));
            if (fabsf(angle[0]) > HOLD_MAX_TILT_DEG || fabsf(angle[1]) > HOLD_MAX_TILT_DEG) {
                why = "tilting too far";
            }
        }
        bool hit = false;
        for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
            float correction = corrections[m];
            if (fabsf(correction) > HOLD_MAX_CORRECTION) {
                correction = copysignf(HOLD_MAX_CORRECTION, correction);
                hit = true;
            }
            pushed = fmaxf(pushed, fabsf(correction));
            const float duty = fmaxf(0.0f, fminf(max_duty, wanted[m] + correction));
            if (fabsf(duty - applied[m]) >= 0.125f || (duty == 0 && applied[m] != 0)) {
                applied[m] = duty;
                motors_set_fine(m, duty);
            }
            s_ident[n].duty[m] = (uint8_t)lroundf(applied[m]);
        }
        limited += hit ? 1 : 0;
        s_ident[n].gyro[0] = last[0];
        s_ident[n].gyro[1] = last[1];
        s_ident[n].gyro[2] = last[2];
        s_ident[n].phase = phase;
        s_ident_count = n + 1;
        if (why != nullptr) {
            break;
        }
    }
    motors_stop();
    vTaskPrioritySet(nullptr, priority);

    if (why != nullptr) {
        ESP_LOGW(TAG, "hold: STOPPED after %u samples, %s (tilted %.0f deg at most, angles %+.0f %+.0f %+.0f)",
                 (unsigned)s_ident_count, why, tilted, angle[0], angle[1], angle[2]);
    } else {
        ESP_LOGI(TAG, "hold: recorded %u samples, %lu late wake-ups, the loop moved a motor by %.1f at most "
                      "(%lu samples at the limit), tilted %.0f deg at most, ended at %+.0f %+.0f %+.0f deg",
                 (unsigned)s_ident_count, (unsigned long)s_ident_late, pushed, (unsigned long)limited, tilted,
                 angle[0], angle[1], angle[2]);
    }
    ident_dump();
}

static bool standing_tilt(const char *name, float *roll_deg, float *pitch_deg, float up[3] = nullptr,
                          float *weight_g = nullptr) {
    float bias[3], gravity[3], measured[3];
    if (!imu_reference(name, bias, gravity, measured)) {
        return false;
    }
    up_angles(measured, roll_deg, pitch_deg);
    if (weight_g != nullptr) {
        *weight_g = sqrtf(gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2]);
    }
    if (up != nullptr) {
        for (int i = 0; i < 3; i++) {
            up[i] = measured[i];
        }
    }
    return true;
}

static void att(long gain_hundredths, long cue_duty) {
    if (!imu_init()) {
        ESP_LOGW(TAG, "att: refused, the IMU is not ready");
        return;
    }
    const float gain = gain_hundredths / 100.0f;
    s_ident_count = 0;
    s_att_count = 0;
    s_ident_kind = "att";
    s_ident_pre_ms = 0;
    s_ident_pulse_ms = IDENT_SAMPLES * IDENT_STEP_MS;
    s_ident_rest_ms = 0;
    s_ident_base = 0;
    s_ident_delta = 0;
    s_ident_battery = 0;
    s_ident_late = 0;
    s_ident_yaw_step = 0;
    for (int i = 0; i < 3; i++) {
        s_ident_bias[i] = 0;
        s_ident_damp[i] = 0;
    }

    const char *why = nullptr;
    float up[3], weight, still_rms = 0;
    bool still = false;
    const int64_t give_up = esp_timer_get_time() + (int64_t)ATT_STILL_MAX_MS * 1000;
    while (!still && esp_timer_get_time() < give_up) {
        uint32_t waited_ms;
        float left_dps;
        if (!wait_calm(&why, &waited_ms, &left_dps) || !hanging_bias(s_ident_bias, &still_rms, &why)) {
            ESP_LOGW(TAG, "att: STOPPED before the start, %s", why);
            return;
        }
        if (left_dps > HANG_CALM_DPS || still_rms > ATT_STILL_DPS) {
            continue;
        }
        if (!standing_tilt("att", &s_att_stand[0], &s_att_stand[1], up, &weight)) {
            return;
        }
        float after[3], after_rms;
        if (!hanging_bias(after, &after_rms, &why)) {
            ESP_LOGW(TAG, "att: STOPPED before the start, %s", why);
            return;
        }
        still = after_rms <= ATT_STILL_DPS && fabsf(after[0] - s_ident_bias[0]) <= ATT_STILL_DPS &&
                fabsf(after[1] - s_ident_bias[1]) <= ATT_STILL_DPS &&
                fabsf(after[2] - s_ident_bias[2]) <= ATT_STILL_DPS;
    }
    if (!still) {
        ESP_LOGW(TAG, "att: refused, the drone never stayed still for 2 s");
        return;
    }
    s_att_after[0] = s_att_after[1] = 0;
    s_att_gain = gain;
    s_att_cut = false;
    ESP_LOGI(TAG, "att: still, gyro bias %+.2f %+.2f %+.2f deg/s, standing at roll %+.1f pitch %+.1f deg, the "
                  "accelerometer pulling at %.2f /s: move the drone now, %lu ms are recorded",
             s_ident_bias[0], s_ident_bias[1], s_ident_bias[2], s_att_stand[0], s_att_stand[1], gain,
             (unsigned long)(IDENT_SAMPLES * IDENT_STEP_MS));
    if (cue_duty > 0) {
        ESP_LOGW(TAG, "att: motor %u turns for %lu ms at %ld/255 as the signal, the supply is not checked for it",
                 ATT_CUE_MOTOR + 1, (unsigned long)ATT_CUE_MS, cue_duty);
    }

    Attitude attitude;
    attitude_start(&attitude, up, weight);
    float dead[3] = {up[0], up[1], up[2]};
    int16_t last[3] = {0, 0, 0};
    float rate[3] = {0, 0, 0};

    const UBaseType_t priority = uxTaskPriorityGet(nullptr);
    vTaskPrioritySet(nullptr, IDENT_PRIORITY);
    TickType_t wake = xTaskGetTickCount();
    for (size_t n = 0; n < IDENT_SAMPLES; n++) {
        const TickType_t before = xTaskGetTickCount();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IDENT_STEP_MS));
        if (xTaskGetTickCount() - before > pdMS_TO_TICKS(IDENT_STEP_MS) + 1) {
            s_ident_late++;
        }
        if (!keep_running(&why)) {
            break;
        }
        uint8_t phase = 0;
        float g[3], a[3];
        const bool read = imu_read(g, a);
        if (read) {
            for (int i = 0; i < 3; i++) {
                last[i] = (int16_t)lroundf(fmaxf(-1600.0f, fminf(1600.0f, g[i])) * IDENT_UNITS_PER_DPS);
                rate[i] = g[i] - s_ident_bias[i];
            }
        } else {
            phase |= IDENT_MISSED;
        }
        attitude_step(&attitude, rate, read ? a : nullptr, gain);
        up_turn(dead, rate);
        const uint8_t cue = n * IDENT_STEP_MS < ATT_CUE_MS ? (uint8_t)cue_duty : 0;
        if (cue_duty > 0 && n * IDENT_STEP_MS <= ATT_CUE_MS) {
            motors_set(ATT_CUE_MOTOR, cue);
        }
        s_ident[n] = {{last[0], last[1], last[2]}, phase, {0, 0, 0, 0}};
        s_ident[n].duty[ATT_CUE_MOTOR] = cue;
        s_ident_count = n + 1;
    }
    motors_stop();
    vTaskPrioritySet(nullptr, priority);

    float roll, pitch, dead_roll, dead_pitch;
    up_angles(attitude.up, &roll, &pitch);
    up_angles(dead, &dead_roll, &dead_pitch);
    if (why != nullptr) {
        ESP_LOGW(TAG, "att: STOPPED after %u samples, %s", (unsigned)s_ident_count, why);
        return;
    }
    ESP_LOGI(TAG, "att: recorded %u samples, %lu late wake-ups, ends at roll %+.1f pitch %+.1f deg, the gyro "
                  "alone says roll %+.1f pitch %+.1f",
             (unsigned)s_ident_count, (unsigned long)s_ident_late, roll, pitch, dead_roll, dead_pitch);
    ident_dump();
}

static void level(void) {
    float roll, pitch;
    if (!imu_init() || !standing_tilt("level", &roll, &pitch)) {
        ESP_LOGW(TAG, "level: the IMU does not answer");
        return;
    }
    ESP_LOGI(TAG, "level: roll %+.1f deg (positive: motors 1 and 3 up), pitch %+.1f deg (positive: motors 1 and 2 up)",
             roll, pitch);
}

static const uint32_t HOP_START_MS = 200;
static const float HOP_START_DUTY = 40.0f;
static const float HOP_RAMP_DUTY_PER_S = 30.0f;
static const float HOP_FREE_RAMP_DUTY_PER_S = 100.0f;
static const long HOP_DEFAULT_HOLD_MS = 1000;
static const long HOP_MAX_HOLD_MS = 6000;
static const uint32_t HOP_DROP_MS = 100;
static const float HOP_SINK_SHARE = 0.92f;
static const float HOP_SINK_DUTY_PER_S = 20.0f;
static const float HOP_LANDED_LOAD = 1.5f;
static const float HOP_MAX_CORRECTION = 25.0f;
static const float HOP_MAX_TILT_DEG = 20.0f;
static const float HOP_MAX_RATE_DPS = 400.0f;
static const uint8_t HOP_FREE = 1 << 4;
static const uint8_t HOP_SETTLE = 1 << 5;
static const uint32_t HOP_SETTLE_MS = 1000;
static const float HOP_MAX_LEVEL_DEG = 5.0f;
static const long HOP_MAX_LEAN_TENTHS = 40;
static const float HOP_SUPPLY_BLEND = 0.12f;
static const float HOP_MAX_BOOST = 1.3f;

static void hop(long top, long hold_ms, long free_from, float lean_roll_deg, float lean_pitch_deg,
                float flight_gain, float position_loop, float position_lean, float probe_deg, float height_m,
                float height_duty, float ramp_per_s) {
    const bool fused = flight_gain > 0.0f;
    if (!fused) {
        position_loop = 0;
        probe_deg = 0;
    }
    if (position_loop <= 0 || probe_deg > 0 || height_duty <= 0) {
        height_m = 0;
    }
    const long stay_ms = hold_ms;
    if (height_m <= 0) {
        ramp_per_s = 0;
    }
    if (height_m > 0 && ramp_per_s <= 0) {
        hold_ms += (long)(fmaxf(0.0f, height_m - ALT_LAND_M) / ALT_SINK_MPS * 1000.0f) + (long)ALT_LAND_MS;
    }
    if (probe_deg > 0) {
        position_loop = 0;
        if (hold_ms < (long)(HOP_PROBE_LEAD_MS + HOP_PROBE_STEPS * HOP_PROBE_STEP_MS)) {
            ESP_LOGW(TAG, "hop: refused, the probe needs the top held %lu ms",
                     (unsigned long)(HOP_PROBE_LEAD_MS + HOP_PROBE_STEPS * HOP_PROBE_STEP_MS));
            return;
        }
    }
    float volts;
    if (!supply_ok("hop", &volts)) {
        return;
    }
    if (!s_gains_set) {
        ESP_LOGW(TAG, "hop: refused, no gains yet (tools/drone.py hop sends them)");
        return;
    }
    if (!imu_init()) {
        ESP_LOGW(TAG, "hop: refused, the IMU is not ready");
        return;
    }
    const float by_volts = IDENT_MAX_MOTOR_VOLTS / volts * 255.0f;
    const float max_duty = by_volts < IDENT_MAX_DUTY ? by_volts : IDENT_MAX_DUTY;
    if (top <= 0) {
        ESP_LOGW(TAG, "hop: refused, give the top duty (the limit is %.0f)", max_duty);
        return;
    }
    const float top_duty = top > max_duty ? max_duty : (float)top;
    if (top_duty <= HOP_START_DUTY) {
        ESP_LOGW(TAG, "hop: refused, a top of %.0f is no more than the %.0f the motors start at", top_duty,
                 HOP_START_DUTY);
        return;
    }
    const bool frees = free_from > 0 && free_from <= top_duty;
    const float free_duty = !frees ? top_duty : fmaxf(HOP_START_DUTY, (float)free_from);
    const uint32_t up_ms = HOP_START_MS + (uint32_t)((free_duty - HOP_START_DUTY) / HOP_RAMP_DUTY_PER_S * 1000.0f) +
                           (uint32_t)((top_duty - free_duty) / HOP_FREE_RAMP_DUTY_PER_S * 1000.0f);
    const float sink_duty = fmaxf(HOP_START_DUTY, top_duty * HOP_SINK_SHARE);
    const uint32_t sink_ms = (uint32_t)((sink_duty - HOP_START_DUTY) / HOP_SINK_DUTY_PER_S * 1000.0f);
    const uint32_t down_all_ms = HOP_DROP_MS + sink_ms;
    const uint32_t total_ms = up_ms + (uint32_t)hold_ms + down_all_ms;
    if ((total_ms + HOP_SETTLE_MS) / IDENT_STEP_MS + 2 > HOP_SAMPLES) {
        ESP_LOGW(TAG, "hop: refused, %lu ms is more than can be recorded", (unsigned long)total_ms);
        return;
    }
    if (frees) {
        ESP_LOGI(TAG, "hop: up to %.0f/255 (%.2f V average, the limit is %.0f) in %lu ms, the loop holding from "
                      "%.0f on, held %ld ms, down in %lu ms",
                 top_duty, volts * top_duty / 255.0f, max_duty, (unsigned long)up_ms, free_duty, hold_ms,
                 (unsigned long)down_all_ms);
    } else {
        ESP_LOGI(TAG, "hop: up to %.0f/255 (%.2f V average, the limit is %.0f) in %lu ms, the loop only damping, "
                      "held %ld ms, down in %lu ms",
                 top_duty, volts * top_duty / 255.0f, max_duty, (unsigned long)up_ms, hold_ms,
                 (unsigned long)down_all_ms);
    }
    ESP_LOGI(TAG, "hop: the duties are raised as the battery sags under the load, by %.0f %% at most, so that the "
                  "voltages given here hold in flight",
             (HOP_MAX_BOOST - 1.0f) * 100.0f);

    s_ident_count = 0;
    s_att_count = 0;
    s_ident_kind = "hop";
    s_ident_pre_ms = up_ms;
    s_ident_pulse_ms = (uint32_t)hold_ms;
    s_ident_rest_ms = down_all_ms;
    s_ident_base = (uint8_t)lroundf(top_duty);
    s_ident_delta = frees ? (uint8_t)lroundf(free_duty) : 0;
    s_ident_battery = volts;
    s_ident_late = 0;
    s_ident_yaw_step = 0;
    for (int i = 0; i < 3; i++) {
        s_ident_bias[i] = 0;
        s_ident_damp[i] = 0;
    }

    const char *why = nullptr;
    uint32_t waited_ms;
    float left_dps, still_rms;
    if (!wait_calm(&why, &waited_ms, &left_dps) || !hanging_bias(s_ident_bias, &still_rms, &why)) {
        ESP_LOGW(TAG, "hop: STOPPED before the motors started, %s", why);
        return;
    }
    if (left_dps > HANG_CALM_DPS) {
        ESP_LOGW(TAG, "hop: refused, the drone is still moving at %.0f deg/s", left_dps);
        return;
    }
    float stand_roll = 0, stand_pitch = 0;
    float up[3], weight;
    if (!standing_tilt("hop", &stand_roll, &stand_pitch, up, &weight)) {
        return;
    }
    s_att_stand[0] = stand_roll;
    s_att_stand[1] = stand_pitch;
    s_att_after[0] = s_att_after[1] = 0;
    s_att_gain = flight_gain;
    s_att_cut = false;
    s_position_loop = position_loop;
    s_position_lean = position_lean;
    s_probe_deg = probe_deg;
    s_height_m = height_m;
    s_height_duty = height_m > 0 ? height_duty : 0;
    s_height_ramp = ramp_per_s;
    s_height_reached_m = 0;
    s_position_refused = 0;
    s_position_known = false;
    s_position_moved[0] = s_position_moved[1] = 0;
    ESP_LOGI(TAG, "hop: still, gyro bias %+.2f %+.2f %+.2f deg/s, moving %.2f deg/s rms, standing at roll %+.1f "
                  "pitch %+.1f deg from level, to fly at roll %+.1f pitch %+.1f",
             s_ident_bias[0], s_ident_bias[1], s_ident_bias[2], still_rms, stand_roll, stand_pitch, lean_roll_deg,
             lean_pitch_deg);
    if (fused) {
        ESP_LOGI(TAG, "hop: the angle comes from the gyro and the accelerometer, which pulls at %.2f /s in flight",
                 flight_gain);
    } else {
        ESP_LOGI(TAG, "hop: the angle comes from the gyro alone, the accelerometer is only recorded");
    }
    if (position_loop > 0) {
        ESP_LOGI(TAG, "hop: holds the place it leaves the floor from, by the anchors, at %.2f rad/s, "
                      "leaning %.1f deg at most to come back and %.1f more against a steady push, cut %.0f cm away",
                 position_loop, position_lean, POS_MAX_BIAS_LEAN_DEG,
                 POS_MAX_AWAY_M * 100.0f);
    } else if (probe_deg > 0) {
        ESP_LOGI(TAG, "hop: probes its heading, leaning %.1f deg in pitch and, a step later, in roll, each way for %lu ms, from "
                      "%lu ms after the top; the place is not held, cut %.0f cm away",
                 probe_deg, (unsigned long)HOP_PROBE_STEP_MS, (unsigned long)HOP_PROBE_LEAD_MS,
                 POS_MAX_AWAY_M * 100.0f);
    } else {
        ESP_LOGI(TAG, "hop: the position from the anchors is followed and recorded, not held");
    }
    if (ramp_per_s > 0) {
        ESP_LOGI(TAG, "hop: no height loop; from the top on, %.1f/255 more each second while it is under %.0f cm, "
                      "%.0f/255 more at most (%.2f V average); brought down at %.0f cm by its own figure, or if "
                      "the anchors stop giving a height",
                 ramp_per_s, ALT_RAMP_UNTIL_M * 100.0f, height_duty,
                 volts * fminf(max_duty, top_duty + height_duty) / 255.0f, height_m * 100.0f);
    } else if (height_m > 0) {
        ESP_LOGI(TAG, "hop: climbs to %.0f cm by the anchors at %.0f cm/s, with %.0f/255 more at most (%.2f V average), "
                      "stays %ld ms from the top on, comes down at %.0f cm/s; brought down if it is %.0f cm over that",
                 height_m * 100.0f, ALT_CLIMB_MPS * 100.0f, height_duty,
                 volts * fminf(max_duty, top_duty + height_duty) / 255.0f, stay_ms, ALT_SINK_MPS * 100.0f,
                 ALT_MAX_OVER_M * 100.0f);
    }
    Attitude attitude;
    attitude_start(&attitude, up, weight);
    float dead[3] = {up[0], up[1], up[2]};

    const float dt = IDENT_STEP_MS / 1000.0f;
    int16_t last[3] = {0, 0, 0};
    float rate[3] = {0, 0, 0};
    float turned[3] = {0, 0, 0};
    float target[3] = {
        fused ? lean_roll_deg : lean_roll_deg - fmaxf(-HOP_MAX_LEVEL_DEG, fminf(HOP_MAX_LEVEL_DEG, stand_roll)),
        fused ? lean_pitch_deg : lean_pitch_deg - fmaxf(-HOP_MAX_LEVEL_DEG, fminf(HOP_MAX_LEVEL_DEG, stand_pitch)),
        0};
    const float level[2] = {lean_roll_deg, lean_pitch_deg};
    PositionHold position;
    position_start(&position);
    HeightHold height;
    height_start(&height);
    float supply = volts, boost = 1.0f;
    const float push_per_duty = 2.0f * POS_GRAVITY_MPS2 / top_duty;
    bool sinking = false;
    AttitudeLoop loop;
    loop_start(&loop);
    float applied[MOTOR_COUNT] = {0, 0, 0, 0};
    float pushed = 0, tilted = 0, throttle = 0;
    uint32_t limited = 0;
    bool free = false, landed = false, called_down = false;
    int64_t top_at_ms = -1;
    float down_from = top_duty, sink_to = sink_duty;
    uint32_t down_within_ms = down_all_ms;

    const UBaseType_t priority = uxTaskPriorityGet(nullptr);
    vTaskPrioritySet(nullptr, IDENT_PRIORITY);
    TickType_t wake = xTaskGetTickCount();
    for (size_t n = 0; n < HOP_SAMPLES; n++) {
        const TickType_t before = xTaskGetTickCount();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IDENT_STEP_MS));
        if (xTaskGetTickCount() - before > pdMS_TO_TICKS(IDENT_STEP_MS) + 1) {
            s_ident_late++;
        }
        if (!keep_running(&why)) {
            break;
        }

        uint8_t phase = 0;
        bool too_fast = false;
        float g[3], a[3];
        const bool read = imu_read(g, a);
        if (read) {
            for (int i = 0; i < 3; i++) {
                last[i] = (int16_t)lroundf(fmaxf(-1600.0f, fminf(1600.0f, g[i])) * IDENT_UNITS_PER_DPS);
                rate[i] = g[i] - s_ident_bias[i];
            }
            too_fast = fabsf(rate[0]) > HOP_MAX_RATE_DPS || fabsf(rate[1]) > HOP_MAX_RATE_DPS ||
                       fabsf(rate[2]) > HOP_MAX_RATE_DPS;
        } else {
            phase |= IDENT_MISSED;
        }

        const uint32_t t = n * IDENT_STEP_MS;
        if (s_land && !called_down && t >= HOP_START_MS && (top_at_ms < 0 || t < top_at_ms + hold_ms)) {
            called_down = true;
            if (top_at_ms < 0) {
                top_at_ms = t;
            }
            hold_ms = (long)(t - top_at_ms);
            down_from = throttle;
            sink_to = fmaxf(HOP_START_DUTY, down_from * HOP_SINK_SHARE);
            down_within_ms = HOP_DROP_MS + (uint32_t)((sink_to - HOP_START_DUTY) / HOP_SINK_DUTY_PER_S * 1000.0f);
        }
        if (t < HOP_START_MS) {
            throttle = HOP_START_DUTY * t / HOP_START_MS;
            phase |= IDENT_RAMPING;
        } else if (top_at_ms < 0) {
            throttle += (free ? HOP_FREE_RAMP_DUTY_PER_S : HOP_RAMP_DUTY_PER_S) * dt;
            phase |= IDENT_RAMPING;
            if (throttle >= top_duty) {
                throttle = top_duty;
                top_at_ms = t;
            }
        } else if (t < top_at_ms + hold_ms) {
            throttle = fminf(max_duty, top_duty + height.extra);
        } else {
            if (!sinking && !called_down) {
                down_from = throttle;
                sink_to = fmaxf(HOP_START_DUTY, down_from * HOP_SINK_SHARE);
                down_within_ms = HOP_DROP_MS + (uint32_t)((sink_to - HOP_START_DUTY) / HOP_SINK_DUTY_PER_S * 1000.0f);
            }
            sinking = true;
            const uint32_t down_ms = t - (uint32_t)top_at_ms - (uint32_t)hold_ms;
            if (down_ms >= down_within_ms) {
                break;
            }
            throttle = down_ms < HOP_DROP_MS
                           ? down_from + (sink_to - down_from) * down_ms / HOP_DROP_MS
                           : sink_to - HOP_SINK_DUTY_PER_S * (down_ms - HOP_DROP_MS) / 1000.0f;
            phase |= IDENT_STATE_AFTER;
        }
        if (too_fast) {
            if (phase & IDENT_STATE_AFTER) {
                landed = true;
                break;
            }
            why = "turning too fast";
        }
        if (frees && !free && throttle >= free_duty) {
            free = true;
        }
        if (free) {
            phase |= HOP_FREE;
        } else {
            for (int i = 0; i < 3; i++) {
                loop.integral[i] = 0;
                loop.angle[i] = 0;
            }
        }
        const size_t recorded = s_att_count;
        attitude_step(&attitude, rate, read ? a : nullptr, free ? flight_gain : ATT_GROUND_GAIN_PER_S);
        if ((phase & IDENT_STATE_AFTER) && attitude.load > HOP_LANDED_LOAD) {
            landed = true;
        }
        up_turn(dead, rate);
        loop_turn(&loop, rate);
        if (fused) {
            up_angles(attitude.up, &loop.angle[0], &loop.angle[1]);
        }
        if (attitude.steps == 0) {
            const float seen = battery_read_volts_fast();
            if (seen > 0) {
                supply += HOP_SUPPLY_BLEND * (seen - supply);
            }
            boost = fmaxf(1.0f, fminf(HOP_MAX_BOOST, volts / supply));
            if (s_att_count > recorded) {
                s_att[s_att_count - 1].supply_mv = (int16_t)lroundf(supply * 1000.0f);
            }
        }
        if (fused && attitude.steps == 0) {
            position_step(&position, free, loop.angle, level, ATT_BLOCK * dt, position_loop, position_lean,
                          s_att_count > recorded ? &s_att[s_att_count - 1] : nullptr);
            const bool at_top = top_at_ms >= 0 && t < top_at_ms + hold_ms;
            height_step(&height, free, at_top, at_top && t >= top_at_ms + stay_ms, ATT_BLOCK * dt, height_m,
                        push_per_duty, height_duty, ramp_per_s,
                        s_att_count > recorded ? &s_att[s_att_count - 1] : nullptr);
            if (height_m > 0 &&
                (height.lost || height.height > height_m + (ramp_per_s > 0 ? 0.0f : ALT_MAX_OVER_M))) {
                s_land = true;
            }
            float probe[2] = {0, 0};
            if (probe_deg > 0 && top_at_ms >= 0 && t >= top_at_ms + HOP_PROBE_LEAD_MS) {
                const uint32_t step = (t - (uint32_t)top_at_ms - HOP_PROBE_LEAD_MS) / HOP_PROBE_STEP_MS;
                if (step < HOP_PROBE_STEPS) {
                    probe[1] = step < 4 ? probe_deg * HOP_PROBE_SIGNS[step] : 0;
                    probe[0] = step > 0 ? probe_deg * HOP_PROBE_SIGNS[step - 1] : 0;
                }
            }
            target[0] = level[0] + position.lean[0] + probe[0];
            target[1] = level[1] + position.lean[1] + probe[1];
            if ((position_loop > 0 || probe_deg > 0) && position.away > POS_MAX_AWAY_M) {
                why = "too far from where it took off";
            }
        }

        float corrections[MOTOR_COUNT];
        loop_step(&loop, rate, target, loop_scale(&loop, throttle), corrections);
        for (int i = 0; i < 3; i++) {
            turned[i] += rate[i] * dt;
        }
        tilted = fmaxf(tilted, fmaxf(fabsf(turned[0]), fabsf(turned[1])));
        if (fabsf(turned[0]) > HOP_MAX_TILT_DEG || fabsf(turned[1]) > HOP_MAX_TILT_DEG) {
            why = "tilting too far";
        }
        bool hit = false;
        for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
            float correction = t < HOP_START_MS ? 0.0f : corrections[m];
            if (fabsf(correction) > HOP_MAX_CORRECTION) {
                correction = copysignf(HOP_MAX_CORRECTION, correction);
                hit = true;
            }
            pushed = fmaxf(pushed, fabsf(correction));
            const float trimmed = throttle * (1.0f + loop.gains.trim[m]);
            const float duty = fmaxf(0.0f, fminf(max_duty, (trimmed + correction) * boost));
            if (fabsf(duty - applied[m]) >= 0.125f || (duty == 0 && applied[m] != 0)) {
                applied[m] = duty;
                motors_set_fine(m, duty);
            }
            s_ident[n].duty[m] = (uint8_t)lroundf(applied[m]);
        }
        limited += hit ? 1 : 0;
        s_ident[n].gyro[0] = last[0];
        s_ident[n].gyro[1] = last[1];
        s_ident[n].gyro[2] = last[2];
        s_ident[n].phase = phase;
        s_ident_count = n + 1;
        if (why != nullptr || landed) {
            break;
        }
    }
    motors_stop();
    const size_t flown = s_ident_count;
    for (size_t n = flown; n < HOP_SAMPLES && n - flown < HOP_SETTLE_MS / IDENT_STEP_MS; n++) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IDENT_STEP_MS));
        uint8_t phase = HOP_SETTLE;
        float g[3], a[3];
        const bool read = imu_read(g, a);
        if (read) {
            for (int i = 0; i < 3; i++) {
                last[i] = (int16_t)lroundf(fmaxf(-1600.0f, fminf(1600.0f, g[i])) * IDENT_UNITS_PER_DPS);
                rate[i] = g[i] - s_ident_bias[i];
            }
        } else {
            phase |= IDENT_MISSED;
        }
        attitude_step(&attitude, rate, read ? a : nullptr, 0.0f);
        up_turn(dead, rate);
        s_ident[n] = {{last[0], last[1], last[2]}, phase, {0, 0, 0, 0}};
        s_ident_count = n + 1;
    }
    vTaskPrioritySet(nullptr, priority);

    s_att_cut = why != nullptr;
    s_position_refused = position.refused;
    s_position_known = position.known;
    s_position_moved[0] = position.moved[0];
    s_position_moved[1] = position.moved[1];
    s_height_reached_m = height.highest;
    if (height_m > 0) {
        ESP_LOGI(TAG, "hop: by the anchors it reached %.0f cm, %lu heights refused", height.highest * 100.0f,
                 (unsigned long)height.refused);
    }
    if (!position.known) {
        ESP_LOGW(TAG, "hop: no position came from the anchors");
    } else {
        ESP_LOGI(TAG, "hop: by the anchors it ended %+.0f cm toward motors 3-4 and %+.0f cm toward motors 1-3 of "
                      "the place it held, %lu positions refused, lost and found again %lu times, leaned %.1f deg at most",
                 (position.position[0] - position.target[0]) * 100.0f,
                 (position.position[1] - position.target[1]) * 100.0f, (unsigned long)position.refused,
                 (unsigned long)position.found_again, position.leaned);
    }
    if (position.reseated > 0) {
        ESP_LOGW(TAG, "hop: once in the air the anchors saw it %+.0f cm toward motors 3-4 and %+.0f cm toward motors "
                      "1-3 of where they saw it on the floor, without a lean to explain it: the place on the floor "
                      "was wrong, the place held was moved by as much",
                 position.moved[0] * 100.0f, position.moved[1] * 100.0f);
    }
    float kept_roll, kept_pitch, dead_roll, dead_pitch;
    up_angles(attitude.up, &kept_roll, &kept_pitch);
    up_angles(dead, &dead_roll, &dead_pitch);
    if (standing_tilt("hop landing", &s_att_after[0], &s_att_after[1])) {
        ESP_LOGI(TAG, "hop: back on the floor at roll %+.1f pitch %+.1f deg, where the gyro alone says %+.1f %+.1f "
                      "and the gyro with the accelerometer %+.1f %+.1f",
                 s_att_after[0], s_att_after[1], dead_roll, dead_pitch, kept_roll, kept_pitch);
    }

    if (why != nullptr) {
        ESP_LOGW(TAG, "hop: CUT after %lu ms at %.0f/255, %s (tilted %.0f deg at most, turned %+.0f %+.0f %+.0f)",
                 (unsigned long)(flown * IDENT_STEP_MS), throttle, why, tilted, turned[0], turned[1],
                 turned[2]);
    } else {
        ESP_LOGI(TAG, "hop: done%s, %lu late wake-ups, the loop moved a motor by %.1f at most (%lu samples at the "
                      "limit), tilted %.0f deg at most, ended at %+.0f %+.0f %+.0f deg",
                 landed ? " (cut as it touched down)" : "", (unsigned long)s_ident_late, pushed, (unsigned long)limited, tilted, turned[0], turned[1],
                 turned[2]);
    }
    if (called_down) {
        ESP_LOGW(TAG, "hop: brought down on request, %ld ms after the top", hold_ms);
    }
    ident_dump();
}

static long argument(const char *line, long fallback) {
    const char *space = strchr(line, ' ');
    return space ? strtol(space + 1, nullptr, 10) : fallback;
}

static void run(const char *line) {
    if (line[0] == 'm' && ((line[1] >= '1' && line[1] <= '4') || line[1] == 'a') &&
        (line[2] == '\0' || line[2] == ' ')) {
        const long duty = argument(line, PULSE_DEFAULT_DUTY);
        const uint8_t mask = line[1] == 'a' ? 0x0F : (uint8_t)(1 << (line[1] - '1'));
        pulse(mask, (uint8_t)(duty < 0 ? 0 : duty > PULSE_MAX_DUTY ? PULSE_MAX_DUTY : duty));
    } else if (line[0] == 't' && line[1] == ' ') {
        const long duty = argument(line, 0);
        thrust((uint8_t)(duty < 0 ? 0 : duty > THRUST_MAX_DUTY ? THRUST_MAX_DUTY : duty));
    } else if (strcmp(line, "to") == 0) {
        takeoff();
    } else if (strcmp(line, "spin") == 0 || strncmp(line, "spin ", 5) == 0) {
        const long duty = argument(line, SPIN_DEFAULT_DUTY);
        spin((uint8_t)(duty < 0 ? 0 : duty > PULSE_MAX_DUTY ? PULSE_MAX_DUTY : duty));
    } else if (strcmp(line, "identdump") == 0) {
        ident_dump();
    } else if (strcmp(line, "ident") == 0 || strncmp(line, "ident ", 6) == 0) {
        long base = IDENT_DEFAULT_BASE, delta = IDENT_DEFAULT_DELTA, damp = IDENT_DEFAULT_DAMP_PERCENT;
        sscanf(line + 5, "%ld %ld %ld", &base, &delta, &damp);
        ident((uint8_t)(base < 0 ? 0 : base > IDENT_MAX_BASE ? IDENT_MAX_BASE : base),
              (uint8_t)(delta < 0 ? 0 : delta > IDENT_MAX_DELTA ? IDENT_MAX_DELTA : delta),
              damp < 0 ? 0 : damp > IDENT_MAX_DAMP_PERCENT ? IDENT_MAX_DAMP_PERCENT : damp);
    } else if (strcmp(line, "level") == 0) {
        level();
    } else if (strcmp(line, "quiet") == 0 || strncmp(line, "quiet ", 6) == 0) {
        long seconds = QUIET_DEFAULT_S;
        sscanf(line + 5, "%ld", &seconds);
        seconds = seconds < 0 ? 0 : seconds > QUIET_MAX_S ? QUIET_MAX_S : seconds;
        uwb_tag_quiet((uint32_t)seconds);
        ESP_LOGI(TAG, "quiet: the radio asks no anchor for %ld s, so that they can measure each other", seconds);
    } else if (strcmp(line, "att") == 0 || strncmp(line, "att ", 4) == 0) {
        long gain = ATT_DEFAULT_GAIN_HUNDREDTHS, cue = 0;
        sscanf(line + 3, "%ld %ld", &gain, &cue);
        att(gain < 0 ? 0 : gain > ATT_MAX_GAIN_HUNDREDTHS ? ATT_MAX_GAIN_HUNDREDTHS : gain,
            cue < 0 ? 0 : cue > ATT_CUE_MAX_DUTY ? ATT_CUE_MAX_DUTY : cue);
    } else if (strcmp(line, "hop") == 0 || strncmp(line, "hop ", 4) == 0) {
        long top = 0, hold_ms = HOP_DEFAULT_HOLD_MS, free_from = 0, lean_roll = 0, lean_pitch = 0, fuse = 0;
        long place = 0, place_lean = POS_DEFAULT_LEAN_TENTHS, probe = 0, height_cm = 0, height_duty = 0, ramp = 0;
        sscanf(line + 3, "%ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld", &top, &hold_ms, &free_from, &lean_roll,
               &lean_pitch, &fuse, &place, &place_lean, &probe, &height_cm, &height_duty, &ramp);
        ramp = ramp < 0 ? 0 : ramp > ALT_MAX_RAMP_TENTHS ? ALT_MAX_RAMP_TENTHS : ramp;
        height_cm = height_cm < 0 ? 0 : height_cm > ALT_MAX_CM ? ALT_MAX_CM : height_cm;
        height_duty = height_duty < 0 ? 0 : height_duty > ALT_MAX_DUTY ? ALT_MAX_DUTY : height_duty;
        probe = probe < 0 ? 0 : probe > HOP_MAX_PROBE_TENTHS ? HOP_MAX_PROBE_TENTHS : probe;
        place_lean = place_lean < 0 ? 0 : place_lean > POS_MAX_LEAN_TENTHS ? POS_MAX_LEAN_TENTHS : place_lean;
        place = place < 0 ? 0 : place > POS_MAX_LOOP_HUNDREDTHS ? POS_MAX_LOOP_HUNDREDTHS : place;
        fuse = fuse < 0 ? 0 : fuse > ATT_MAX_GAIN_HUNDREDTHS ? ATT_MAX_GAIN_HUNDREDTHS : fuse;
        lean_roll = lean_roll < -HOP_MAX_LEAN_TENTHS ? -HOP_MAX_LEAN_TENTHS
                    : lean_roll > HOP_MAX_LEAN_TENTHS ? HOP_MAX_LEAN_TENTHS : lean_roll;
        lean_pitch = lean_pitch < -HOP_MAX_LEAN_TENTHS ? -HOP_MAX_LEAN_TENTHS
                     : lean_pitch > HOP_MAX_LEAN_TENTHS ? HOP_MAX_LEAN_TENTHS : lean_pitch;
        hop(top, hold_ms < 0 ? 0 : hold_ms > HOP_MAX_HOLD_MS ? HOP_MAX_HOLD_MS : hold_ms, free_from,
            lean_roll / 10.0f, lean_pitch / 10.0f, fuse / 100.0f, place / 100.0f, place_lean / 10.0f, probe / 10.0f,
            height_cm / 100.0f, (float)height_duty, ramp / 10.0f);
    } else if (strcmp(line, "hold") == 0 || strncmp(line, "hold ", 5) == 0) {
        long base = HOLD_DEFAULT_BASE, kick = HOLD_DEFAULT_KICK, yaw = HOLD_DEFAULT_YAW_DEG;
        sscanf(line + 4, "%ld %ld %ld", &base, &kick, &yaw);
        hold((uint8_t)(base < 0 ? 0 : base > IDENT_MAX_BASE ? IDENT_MAX_BASE : base),
             (uint8_t)(kick < 0 ? 0 : kick > IDENT_MAX_DELTA ? IDENT_MAX_DELTA : kick),
             yaw < -HOLD_MAX_YAW_DEG ? -HOLD_MAX_YAW_DEG : yaw > HOLD_MAX_YAW_DEG ? HOLD_MAX_YAW_DEG : yaw);
    } else if (strcmp(line, "trace") == 0 || strncmp(line, "trace ", 6) == 0) {
        const long duty = argument(line, TRACE_DEFAULT_DUTY);
        trace((uint8_t)(duty < 0 ? 0 : duty > PULSE_MAX_DUTY ? PULSE_MAX_DUTY : duty));
    } else {
        ESP_LOGW(TAG, "unknown command \"%s\" (m1..m4 [duty], ma [duty], t <duty>, to, trace [duty], ident [base] [delta] [damp], spin [duty], hold [base] [kick] [yaw], hop <top> [hold ms] [free from] [roll] [pitch] [fuse] [place] [place lean] [probe] [height cm] [height duty], level, quiet [seconds], att [gain] [cue duty], identdump, stop)", line);
    }
}

static void bench_task(void *arg) {
    char line[COMMAND_LEN];
    for (;;) {
        if (xQueueReceive(s_queue, line, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        s_busy = true;
        s_abort = false;
        s_land = false;
        run(line);
        motors_stop();
        s_busy = false;
        ESP_LOGI(TAG, "ready");
    }
}

void bench_start(void) {
    s_queue = xQueueCreate(2, COMMAND_LEN);
    xTaskCreatePinnedToCore(bench_task, "bench", TASK_STACK_BYTES, nullptr, TASK_PRIORITY, nullptr, TASK_CORE);
}

void bench_command(const char *line) {
    bench_heartbeat();
    if (strcmp(line, "stop") == 0) {
        bench_stop("stop command");
        return;
    }
    if (strcmp(line, "land") == 0) {
        s_land = true;
        ESP_LOGW(TAG, "land: a hop in the air goes down from now");
        return;
    }
    if (strlen(line) >= COMMAND_LEN) {
        ESP_LOGW(TAG, "refused, the command is %u characters long and %u is the most", (unsigned)strlen(line),
                 (unsigned)(COMMAND_LEN - 1));
        return;
    }
    char copy[COMMAND_LEN] = {};
    strlcpy(copy, line, sizeof(copy));
    if (s_busy || xQueueSend(s_queue, copy, 0) != pdTRUE) {
        ESP_LOGW(TAG, "busy, \"%s\" ignored", copy);
    }
}

bool bench_gains(const bench_gains_t *gains) {
    if (s_busy) {
        ESP_LOGW(TAG, "gains: refused, a test is running");
        return false;
    }
    for (int i = 0; i < 3; i++) {
        for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
            if (!(gains->mix[i][m] * IDENT_SIGN[i][m] > 0) || fabsf(gains->mix[i][m]) > GAINS_MAX_MIX) {
                ESP_LOGW(TAG, "gains: refused, mixer axis %d motor %u is %+.4f", i, m + 1, gains->mix[i][m]);
                return false;
            }
        }
        if (!(gains->rate_p[i] > 0 && gains->rate_p[i] <= GAINS_MAX_RATE_P) ||
            !(gains->rate_i[i] >= 0 && gains->rate_i[i] <= GAINS_MAX_RATE_I) ||
            !(gains->rate_d[i] >= 0 && gains->rate_d[i] <= GAINS_MAX_RATE_D) ||
            !(gains->angle_p[i] >= 0 && gains->angle_p[i] <= GAINS_MAX_ANGLE_P)) {
            ESP_LOGW(TAG, "gains: refused, axis %d has rate P %.2f, I %.2f, D %.2f, angle P %.2f", i,
                     gains->rate_p[i], gains->rate_i[i], gains->rate_d[i], gains->angle_p[i]);
            return false;
        }
    }
    for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
        if (!(fabsf(gains->trim[m]) <= GAINS_MAX_TRIM)) {
            ESP_LOGW(TAG, "gains: refused, motor %u trimmed by %+.2f", m + 1, gains->trim[m]);
            return false;
        }
    }
    if (!(gains->d_filter_s >= 0 && gains->d_filter_s <= GAINS_MAX_D_FILTER_S) ||
        !(gains->base >= 1 && gains->base <= IDENT_MAX_BASE)) {
        ESP_LOGW(TAG, "gains: refused, derivative low-pass %.3f s, identified at base %.0f", gains->d_filter_s,
                 gains->base);
        return false;
    }
    s_gains_set = false;
    s_gains = *gains;
    s_gains_set = true;
    ESP_LOGI(TAG, "gains: set, rate P %.1f %.1f %.1f, I %.0f %.0f %.0f, D %.2f %.2f %.2f, angle P %.1f %.1f %.1f, "
                  "identified at base %.0f, motors trimmed by %+.0f %+.0f %+.0f %+.0f %%",
             gains->rate_p[0], gains->rate_p[1], gains->rate_p[2], gains->rate_i[0], gains->rate_i[1],
             gains->rate_i[2], gains->rate_d[0], gains->rate_d[1], gains->rate_d[2], gains->angle_p[0],
             gains->angle_p[1], gains->angle_p[2], gains->base, gains->trim[0] * 100.0f, gains->trim[1] * 100.0f,
             gains->trim[2] * 100.0f, gains->trim[3] * 100.0f);
    return true;
}

void bench_position(float x_m, float y_m, float gap_m) {
    s_position_x_mm = (int32_t)lroundf(x_m * 1000.0f);
    s_position_y_mm = (int32_t)lroundf(y_m * 1000.0f);
    s_position_gap_mm = gap_m < 0 ? -1 : (int32_t)lroundf(gap_m * 1000.0f);
    s_position_at_us = esp_timer_get_time();
    s_position_count++;
}

void bench_heartbeat(void) {
    s_heartbeat_us = esp_timer_get_time();
}

void bench_stop(const char *why) {
    s_abort_reason = why;
    s_abort = true;
    motors_stop();
}

bool bench_busy(void) {
    return s_busy;
}
