#include "motors.h"

#include <math.h>

#include "driver/ledc.h"
#include "esp_err.h"

#include "pins.h"

static const uint32_t PWM_HZ = 20000;
static const ledc_timer_bit_t PWM_BITS = LEDC_TIMER_11_BIT;
static const uint32_t PWM_STEPS = 1 << 11;
static const uint32_t PWM_STEPS_PER_DUTY = PWM_STEPS / 256;
static const ledc_mode_t PWM_MODE = LEDC_LOW_SPEED_MODE;
static const ledc_timer_t PWM_TIMER = LEDC_TIMER_0;
static const uint8_t MOTOR_PINS[MOTOR_COUNT] = {PIN_MOTOR_1, PIN_MOTOR_2, PIN_MOTOR_3, PIN_MOTOR_4};
static const uint32_t PWM_PHASE_STEP = PWM_STEPS / MOTOR_COUNT;

void motors_init(void) {
    ledc_timer_config_t timer = {};
    timer.speed_mode = PWM_MODE;
    timer.duty_resolution = PWM_BITS;
    timer.timer_num = PWM_TIMER;
    timer.freq_hz = PWM_HZ;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        ledc_channel_config_t channel = {};
        channel.gpio_num = MOTOR_PINS[i];
        channel.speed_mode = PWM_MODE;
        channel.channel = (ledc_channel_t)i;
        channel.timer_sel = PWM_TIMER;
        channel.duty = 0;
        channel.hpoint = i * PWM_PHASE_STEP;
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
    }
}

static void set_steps(uint8_t index, uint32_t steps) {
    if (index >= MOTOR_COUNT) {
        return;
    }
    ledc_set_duty_with_hpoint(PWM_MODE, (ledc_channel_t)index, steps, index * PWM_PHASE_STEP);
    ledc_update_duty(PWM_MODE, (ledc_channel_t)index);
}

void motors_set(uint8_t index, uint8_t duty) {
    set_steps(index, duty * PWM_STEPS_PER_DUTY);
}

void motors_set_fine(uint8_t index, float duty) {
    const float clamped = fmaxf(0.0f, fminf(255.0f, duty));
    set_steps(index, (uint32_t)lroundf(clamped * PWM_STEPS_PER_DUTY));
}

void motors_stop(void) {
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        motors_set(i, 0);
    }
}
