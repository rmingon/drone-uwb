#pragma once

#include <stdint.h>

#define MOTOR_COUNT 4

void motors_init(void);
void motors_set(uint8_t index, uint8_t duty);
void motors_set_fine(uint8_t index, float duty);
void motors_stop(void);
