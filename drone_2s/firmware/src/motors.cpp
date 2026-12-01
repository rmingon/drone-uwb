#include "motors.h"

#include "driver/ledc.h"
#include "esp_err.h"

#include "pins.h"

static const uint32_t PWM_HZ = 20000;
static const ledc_mode_t PWM_MODE = LEDC_LOW_SPEED_MODE;
static const ledc_timer_t PWM_TIMER = LEDC_TIMER_0;
static const uint8_t MOTOR_PINS[MOTOR_COUNT] = {PIN_MOTOR_1, PIN_MOTOR_2, PIN_MOTOR_3, PIN_MOTOR_4};

void motors_init(void) {
    ledc_timer_config_t timer = {};
    timer.speed_mode = PWM_MODE;
    timer.duty_resolution = LEDC_TIMER_8_BIT;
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
        channel.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
    }
}

void motors_set(uint8_t index, uint8_t duty) {
    if (index >= MOTOR_COUNT) {
        return;
    }
    ledc_set_duty(PWM_MODE, (ledc_channel_t)index, duty);
    ledc_update_duty(PWM_MODE, (ledc_channel_t)index);
}

void motors_stop(void) {
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        motors_set(i, 0);
    }
}
