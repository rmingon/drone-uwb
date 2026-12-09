#pragma once

#define BENCH_LINK_TIMEOUT_MS 300
#define BENCH_MOTOR_COUNT 4

void bench_start(void);
void bench_command(const char *line);
void bench_heartbeat(void);
void bench_stop(const char *why);
bool bench_busy(void);
typedef struct {
    float mix[3][BENCH_MOTOR_COUNT];
    float rate_p[3];
    float rate_i[3];
    float rate_d[3];
    float angle_p[3];
    float d_filter_s;
    float base;
    float trim[BENCH_MOTOR_COUNT];
} bench_gains_t;
bool bench_gains(const bench_gains_t *gains);
void bench_position(float x_m, float y_m, float gap_m);
