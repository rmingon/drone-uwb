#pragma once

#include <stdint.h>

/* Pin map of the drone_2s board, taken from the netlist of ../drone.kicad_sch.
 * Update this file whenever the schematic changes. */

/* Motors: one low-side N-MOSFET per motor, gate pulled down on the board.
 * A high level turns the motor on, so these take a plain PWM duty cycle and
 * not an ESC servo pulse. */
static const uint8_t PIN_MOTOR_1 = 25; /* Q1, connector J3 */
static const uint8_t PIN_MOTOR_2 = 26; /* Q2, connector J4 */
static const uint8_t PIN_MOTOR_3 = 27; /* Q3, connector J5 */
static const uint8_t PIN_MOTOR_4 = 32; /* Q4, connector J6 */

/* I2C bus shared by the MPU-6050 and the BMP280. */
static const uint8_t PIN_I2C_SDA = 21;
static const uint8_t PIN_I2C_SCL = 22;
static const uint8_t I2C_ADDR_MPU6050 = 0x68; /* AD0 tied to GND */
static const uint8_t I2C_ADDR_BMP280 = 0x76;  /* SDO pulled to GND */
/* The MPU-6050 INT pin is not routed to the ESP32: poll the sensor. */

/* DWM1000 on VSPI. */
static const uint8_t PIN_SPI_SCK = 18;
static const uint8_t PIN_SPI_MISO = 19;
static const uint8_t PIN_SPI_MOSI = 23;
static const uint8_t PIN_DW_SS = 5;
static const uint8_t PIN_DW_IRQ = 16;
static const uint8_t PIN_DW_RST = 33; /* drive low or leave floating, never high */
/* SPI mode of the DW1000: clock idle high, data sampled on the falling edge.
 * The chip latches its mode at reset from GPIO5 (SPIPOL) and GPIO6 (SPIPHA),
 * which the board leaves open. The module of the first assembled board comes
 * up with SPIPOL = 1 and in mode 0 every read is off by one bit (DEV_ID reads
 * 0xBC950360). The self-test reports the mode a module answers in. */
static const uint8_t DW_SPI_MODE = 2;

/* WS2812B status LED (D5). */
static const uint8_t PIN_LED = 14;

/* Battery sense on ADC1 channel 6, through R12 (top) and R13 (bottom). */
static const uint8_t PIN_BAT_LEVEL = 34;
static const float BAT_DIVIDER_TOP_OHMS = 100000.0f;   /* R12 */
static const float BAT_DIVIDER_BOTTOM_OHMS = 33000.0f; /* R13 */
