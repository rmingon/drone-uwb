#pragma once

#include <stdint.h>

static const uint8_t PIN_MOTOR_1 = 25;
static const uint8_t PIN_MOTOR_2 = 26;
static const uint8_t PIN_MOTOR_3 = 27;
static const uint8_t PIN_MOTOR_4 = 32;

static const uint8_t PIN_I2C_SDA = 21;
static const uint8_t PIN_I2C_SCL = 22;
static const uint8_t I2C_ADDR_MPU6050 = 0x68;
static const uint8_t I2C_ADDR_BMP280 = 0x77;

static const uint8_t PIN_SPI_SCK = 18;
static const uint8_t PIN_SPI_MISO = 19;
static const uint8_t PIN_SPI_MOSI = 23;
static const uint8_t PIN_DW_SS = 5;
static const uint8_t PIN_DW_IRQ = 16;
static const uint8_t PIN_DW_RST = 33;
static const uint8_t DW_SPI_MODE = 2;

static const uint8_t PIN_LED = 14;

static const uint8_t PIN_BAT_LEVEL = 34;
static const float BAT_DIVIDER_TOP_OHMS = 100000.0f;
static const float BAT_DIVIDER_BOTTOM_OHMS = 33000.0f;
static const float BAT_CALIBRATION = 7.55f / 7.11f;
