#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <Wire.h>
#include <stdarg.h>

#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"

#include "pins.h"

/* Board self-test: checks every component the ESP32 can reach and prints one
 * PASS/FAIL line per check on the serial port. Built by the "selftest"
 * environment only:
 *
 *   pio run -e selftest -t upload && pio device monitor
 *
 * The test runs at boot and again on the serial command "r". The status LED
 * shows red, green, blue during the run, then stays green (all passed) or red.
 *
 * Motors are never switched on by the test itself. On USB alone the BAT+ rail
 * is fed through D6, a small signal diode, so the motors must not draw from
 * it. "m1" to "m4" pulse one motor and are refused unless the battery sense
 * reads a 2S pack. */

static const uint32_t MOTOR_PWM_HZ = 20000;
static const uint8_t MOTOR_PWM_BITS = 8;
static const uint8_t MOTOR_TEST_DUTY = 40; /* out of 255 */
static const uint32_t MOTOR_TEST_MS = 500;
static const uint8_t MOTOR_PINS[4] = {PIN_MOTOR_1, PIN_MOTOR_2, PIN_MOTOR_3, PIN_MOTOR_4};

/* BAT+ sits near 4.3 V on USB (5 V minus D6) and between 6.0 and 8.4 V on a
 * 2S pack. */
static const float BATTERY_MIN_VOLTS = 6.0f;
static const float BATTERY_MAX_VOLTS = 8.6f;
/* With 11 dB of attenuation the ADC tops out a little above 3.1 V. A sense
 * pin up there carries no information: a full 2S pack only brings it to 2.1 V. */
static const uint32_t SENSE_SATURATED_MILLIVOLTS = 3000;
static const float REGULATOR_OUT_VOLTS = 3.3f;
static const float REGULATOR_DROPOUT_VOLTS = 1.2f; /* LM1117, datasheet */

static const uint8_t LED_LEVEL = 24; /* out of 255, easy on the eyes */

static uint8_t checkCount;
static uint8_t failCount;

static bool mpuReady;
static bool bmpReady;

/* Set while the radio scan runs. RTC memory survives a brownout or a crash,
 * so the next boot can tell that the scan is what reset the board and skip it
 * instead of resetting in a loop. */
static RTC_NOINIT_ATTR uint32_t radioGuard;
static const uint32_t RADIO_GUARD_BUSY = 0xB10C0DE5;
static bool radioResetTheBoard;

/* ---- reporting ---------------------------------------------------------- */

static void printLine(const char* tag, const char* name, const char* fmt, va_list args) {
  char detail[200];
  vsnprintf(detail, sizeof(detail), fmt, args);
  Serial.printf("[%s] %-13s %s\n", tag, name, detail);
}

static void check(bool ok, const char* name, const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  printLine(ok ? "PASS" : "FAIL", name, fmt, args);
  va_end(args);
  checkCount++;
  if (!ok) failCount++;
}

static void info(const char* name, const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  printLine("INFO", name, fmt, args);
  va_end(args);
}

/* ---- motors and supply -------------------------------------------------- */

static void setMotor(uint8_t index, uint8_t duty) {
  ledcWrite(index, duty);
}

static uint32_t readSenseMilliVolts() {
  uint32_t milliVolts = 0;
  for (uint8_t i = 0; i < 16; i++) milliVolts += analogReadMilliVolts(PIN_BAT_LEVEL);
  return milliVolts / 16;
}

static float senseToBatteryVolts(uint32_t senseMilliVolts) {
  return senseMilliVolts / 1000.0f * (BAT_DIVIDER_TOP_OHMS + BAT_DIVIDER_BOTTOM_OHMS) / BAT_DIVIDER_BOTTOM_OHMS;
}

static float readBatteryVolts() {
  return senseToBatteryVolts(readSenseMilliVolts());
}

/* Rough reading of the 3.3 V rail, which no ADC pin sees: the brownout
 * comparator of the ESP32 is stepped through its eight thresholds with its
 * interrupt masked, so that nothing resets. Returns the lowest threshold the
 * rail is under, or 0 when it is above all of them. The thresholds are only
 * good to about 0.1 V. */
static const float BROWNOUT_LEVEL_VOLTS[8] = {2.43f, 2.48f, 2.58f, 2.62f, 2.67f, 2.70f, 2.77f, 2.80f};

static float railCeilingVolts() {
  const uint32_t savedConfig = REG_READ(RTC_CNTL_BROWN_OUT_REG);
  const bool interruptWasOn = REG_GET_BIT(RTC_CNTL_INT_ENA_REG, RTC_CNTL_BROWN_OUT_INT_ENA);
  REG_CLR_BIT(RTC_CNTL_INT_ENA_REG, RTC_CNTL_BROWN_OUT_INT_ENA);
  REG_CLR_BIT(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_RST_ENA);
  REG_SET_BIT(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_ENA);

  float ceiling = 0.0f;
  for (int8_t level = 7; level >= 0; level--) {
    REG_SET_FIELD(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_DBROWN_OUT_THRES, level);
    delay(2);
    if (!REG_GET_BIT(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_DET)) break;
    ceiling = BROWNOUT_LEVEL_VOLTS[level];
  }

  REG_WRITE(RTC_CNTL_BROWN_OUT_REG, savedConfig);
  delay(2);
  REG_WRITE(RTC_CNTL_INT_CLR_REG, RTC_CNTL_BROWN_OUT_INT_CLR);
  if (interruptWasOn) REG_SET_BIT(RTC_CNTL_INT_ENA_REG, RTC_CNTL_BROWN_OUT_INT_ENA);
  return ceiling;
}

static void checkRail(const char* name, float ceiling) {
  if (ceiling == 0.0f) {
    check(true, name, "above %.2f V, the top threshold of the ESP32 brownout comparator", BROWNOUT_LEVEL_VOLTS[7]);
  } else {
    check(false, name, "below %.2f V (the DWM1000 needs 2.8 V, the MPU-6050 2.4 V)", ceiling);
  }
}

static const char* resetReasonName(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "power-on";
    case ESP_RST_SW: return "software reset";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_DEEPSLEEP: return "deep sleep wake";
    case ESP_RST_EXT: return "external reset";
    default: return "unknown";
  }
}

static void testChip() {
  const uint64_t mac = ESP.getEfuseMac();
  const uint8_t* m = (const uint8_t*)&mac;
  info("esp32", "%s rev %u, %u MHz, flash %u MB, MAC %02X:%02X:%02X:%02X:%02X:%02X",
       ESP.getChipModel(), ESP.getChipRevision(), ESP.getCpuFreqMHz(),
       ESP.getFlashChipSize() / (1024 * 1024), m[0], m[1], m[2], m[3], m[4], m[5]);
  info("esp32", "last reset: %s", resetReasonName(esp_reset_reason()));
}

static void testSupply() {
  const uint32_t sense = readSenseMilliVolts();
  const float volts = senseToBatteryVolts(sense);
  if (sense >= SENSE_SATURATED_MILLIVOLTS) {
    check(false, "bat sense", "IO34 at %u mV, ADC saturated: BAT+ is not being divided by R12/R13", sense);
  } else if (volts >= BATTERY_MIN_VOLTS) {
    check(volts <= BATTERY_MAX_VOLTS, "bat sense", "BAT+ %.2f V (IO34 at %u mV), 2S pack connected", volts, sense);
  } else {
    check(volts >= 3.6f && volts <= 5.3f, "bat sense", "BAT+ %.2f V (IO34 at %u mV), USB only (5 V through D6)", volts, sense);
    const float headroom = volts - REGULATOR_OUT_VOLTS;
    info("bat sense", "%.2f V above the 3.3 V rail, the LM1117 needs about %.1f V to regulate%s",
         headroom, REGULATOR_DROPOUT_VOLTS,
         headroom < REGULATOR_DROPOUT_VOLTS ? ": VCC is below 3.3 V" : "");
  }
  checkRail("3v3 rail", railCeilingVolts());
  info("motors", "gates held low, not exercised (m1..m4 with the battery connected)");
}

static void pulseMotor(uint8_t index) {
  const uint32_t sense = readSenseMilliVolts();
  const float volts = senseToBatteryVolts(sense);
  if (sense >= SENSE_SATURATED_MILLIVOLTS) {
    Serial.printf("motor %u: refused, the battery sense is saturated (IO34 at %u mV) so the "
                  "supply cannot be identified.\n", index + 1, sense);
    return;
  }
  if (volts < BATTERY_MIN_VOLTS || volts > BATTERY_MAX_VOLTS) {
    Serial.printf("motor %u: refused, BAT+ is %.2f V. On USB the motor would draw through D6, "
                  "connect the 2S pack first.\n", index + 1, volts);
    return;
  }
  Serial.printf("motor %u: duty %u/255 for %u ms\n", index + 1, MOTOR_TEST_DUTY, MOTOR_TEST_MS);
  setMotor(index, MOTOR_TEST_DUTY);
  delay(MOTOR_TEST_MS);
  setMotor(index, 0);
}

/* ---- I2C ---------------------------------------------------------------- */

static bool i2cRead(uint8_t address, uint8_t reg, uint8_t* buffer, size_t length) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address, length) != length) return false;
  for (size_t i = 0; i < length; i++) buffer[i] = Wire.read();
  return true;
}

static bool i2cWrite(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static void testI2cBus() {
  /* With the bus released both lines must sit high on the board pull-ups. */
  Wire.end();
  pinMode(PIN_I2C_SDA, INPUT);
  pinMode(PIN_I2C_SCL, INPUT);
  delay(2);
  const int sda = digitalRead(PIN_I2C_SDA);
  const int scl = digitalRead(PIN_I2C_SCL);
  check(sda == HIGH && scl == HIGH, "i2c bus", "idle levels SDA=%d SCL=%d (pull-ups R2 and R1)", sda, scl);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  Wire.setTimeOut(50);

  char found[128] = "";
  size_t used = 0;
  for (uint8_t address = 0x08; address < 0x78; address++) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0 && used < sizeof(found) - 6) {
      used += snprintf(found + used, sizeof(found) - used, "0x%02X ", address);
    }
  }
  info("i2c bus", "devices answering: %s", used ? found : "none");
}

/* ---- MPU-6050 ----------------------------------------------------------- */

static const uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;
static const uint8_t MPU_REG_PWR_MGMT_1 = 0x6B;
static const uint8_t MPU_REG_WHO_AM_I = 0x75;
static const float MPU_ACCEL_LSB_PER_G = 16384.0f; /* +-2 g, the reset default */
static const float MPU_GYRO_LSB_PER_DPS = 131.0f;  /* +-250 deg/s, the reset default */

struct ImuSample {
  float accelG[3];
  float gyroDps[3];
  float tempC;
};

static bool mpuReadRaw(uint8_t raw[14]) {
  return i2cRead(I2C_ADDR_MPU6050, MPU_REG_ACCEL_XOUT_H, raw, 14);
}

static ImuSample mpuConvert(const uint8_t raw[14]) {
  ImuSample sample;
  for (uint8_t axis = 0; axis < 3; axis++) {
    sample.accelG[axis] = (int16_t)(raw[2 * axis] << 8 | raw[2 * axis + 1]) / MPU_ACCEL_LSB_PER_G;
    sample.gyroDps[axis] = (int16_t)(raw[8 + 2 * axis] << 8 | raw[9 + 2 * axis]) / MPU_GYRO_LSB_PER_DPS;
  }
  sample.tempC = (int16_t)(raw[6] << 8 | raw[7]) / 340.0f + 36.53f;
  return sample;
}

static void testMpu6050() {
  mpuReady = false;
  uint8_t id = 0;
  if (!i2cRead(I2C_ADDR_MPU6050, MPU_REG_WHO_AM_I, &id, 1)) {
    check(false, "mpu6050", "no answer at 0x%02X", I2C_ADDR_MPU6050);
    return;
  }
  check(id == 0x68, "mpu6050", "WHO_AM_I 0x%02X (a genuine MPU-6050 answers 0x68)", id);

  /* Reset, then leave sleep with the X gyro PLL as clock source. */
  i2cWrite(I2C_ADDR_MPU6050, MPU_REG_PWR_MGMT_1, 0x80);
  delay(100);
  if (!i2cWrite(I2C_ADDR_MPU6050, MPU_REG_PWR_MGMT_1, 0x01)) {
    check(false, "mpu6050", "wake-up write not acknowledged");
    return;
  }
  delay(100);

  /* Mean and spread of the six axes over half a second at rest. */
  const uint8_t sampleCount = 100;
  float sum[6] = {};
  float sumOfSquares[6] = {};
  float tempSum = 0;
  uint8_t first[14];
  bool live = false;
  for (uint8_t i = 0; i < sampleCount; i++) {
    uint8_t raw[14];
    if (!mpuReadRaw(raw)) {
      check(false, "mpu6050", "read failed on sample %u", i);
      return;
    }
    if (i == 0) memcpy(first, raw, sizeof(first));
    else if (memcmp(first, raw, sizeof(first)) != 0) live = true;
    const ImuSample sample = mpuConvert(raw);
    for (uint8_t axis = 0; axis < 3; axis++) {
      sum[axis] += sample.accelG[axis];
      sumOfSquares[axis] += sample.accelG[axis] * sample.accelG[axis];
      sum[3 + axis] += sample.gyroDps[axis];
      sumOfSquares[3 + axis] += sample.gyroDps[axis] * sample.gyroDps[axis];
    }
    tempSum += sample.tempC;
    delay(5);
  }
  check(live, "mpu6050", live ? "samples change between reads" : "identical samples, the sensor is not converting");

  float mean[6];
  float noise[6];
  for (uint8_t i = 0; i < 6; i++) {
    mean[i] = sum[i] / sampleCount;
    noise[i] = sqrtf(fmaxf(0.0f, sumOfSquares[i] / sampleCount - mean[i] * mean[i]));
  }
  const float* a = mean;
  const float* g = mean + 3;
  const float gravity = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  check(gravity > 0.85f && gravity < 1.15f, "mpu6050 accel",
        "mean x %+.2f y %+.2f z %+.2f g, norm %.2f g (1 g expected at rest)", a[0], a[1], a[2], gravity);
  /* The datasheet gives 400 ug/rtHz, a few mg RMS at full bandwidth. */
  const float accelNoise = fmaxf(noise[0], fmaxf(noise[1], noise[2]));
  check(accelNoise < 0.05f, "mpu6050 accel",
        "noise x %.3f y %.3f z %.3f g RMS (under 0.05 expected at rest)", noise[0], noise[1], noise[2]);
  /* The datasheet allows a zero-rate offset of 20 deg/s. */
  const float gyroWorst = fmaxf(fabsf(g[0]), fmaxf(fabsf(g[1]), fabsf(g[2])));
  check(gyroWorst < 25.0f, "mpu6050 gyro",
        "mean x %+.1f y %+.1f z %+.1f deg/s (within 20 of zero expected at rest)", g[0], g[1], g[2]);
  const float gyroNoise = fmaxf(noise[3], fmaxf(noise[4], noise[5]));
  check(gyroNoise < 1.0f, "mpu6050 gyro",
        "noise x %.2f y %.2f z %.2f deg/s RMS (under 1 expected at rest)", noise[3], noise[4], noise[5]);
  info("mpu6050", "die temperature %.1f C", tempSum / sampleCount);
  mpuReady = true;
}

/* ---- BMP280 ------------------------------------------------------------- */

static const uint8_t BMP_REG_CALIB = 0x88;
static const uint8_t BMP_REG_ID = 0xD0;
static const uint8_t BMP_REG_RESET = 0xE0;
static const uint8_t BMP_REG_STATUS = 0xF3;
static const uint8_t BMP_REG_CTRL_MEAS = 0xF4;
static const uint8_t BMP_REG_PRESS_MSB = 0xF7;

/* Address the sensor answered at, normally I2C_ADDR_BMP280. */
static uint8_t bmpAddress = I2C_ADDR_BMP280;

static struct {
  uint16_t t1;
  int16_t t2, t3;
  uint16_t p1;
  int16_t p2, p3, p4, p5, p6, p7, p8, p9;
} bmpCalib;

/* One forced conversion, compensated with the floating point formulas of the
 * BMP280 datasheet (section 8.1). */
static bool bmpMeasure(float* tempC, float* hectoPascals) {
  /* Temperature x2, pressure x16, forced mode. */
  if (!i2cWrite(bmpAddress, BMP_REG_CTRL_MEAS, 0x55)) return false;
  uint8_t status = 0x08;
  for (uint8_t tries = 0; tries < 20 && (status & 0x08); tries++) {
    delay(5);
    if (!i2cRead(bmpAddress, BMP_REG_STATUS, &status, 1)) return false;
  }
  uint8_t raw[6];
  if (!i2cRead(bmpAddress, BMP_REG_PRESS_MSB, raw, sizeof(raw))) return false;
  const int32_t adcP = (int32_t)raw[0] << 12 | (int32_t)raw[1] << 4 | raw[2] >> 4;
  const int32_t adcT = (int32_t)raw[3] << 12 | (int32_t)raw[4] << 4 | raw[5] >> 4;
  if (adcP == 0x80000 || adcT == 0x80000) return false; /* conversion skipped */

  double var1 = (adcT / 16384.0 - bmpCalib.t1 / 1024.0) * bmpCalib.t2;
  double var2 = (adcT / 131072.0 - bmpCalib.t1 / 8192.0) * (adcT / 131072.0 - bmpCalib.t1 / 8192.0) * bmpCalib.t3;
  const double tFine = var1 + var2;
  *tempC = tFine / 5120.0;

  var1 = tFine / 2.0 - 64000.0;
  var2 = var1 * var1 * bmpCalib.p6 / 32768.0;
  var2 = var2 + var1 * bmpCalib.p5 * 2.0;
  var2 = var2 / 4.0 + bmpCalib.p4 * 65536.0;
  var1 = (bmpCalib.p3 * var1 * var1 / 524288.0 + bmpCalib.p2 * var1) / 524288.0;
  var1 = (1.0 + var1 / 32768.0) * bmpCalib.p1;
  if (var1 == 0.0) return false;
  double pascals = 1048576.0 - adcP;
  pascals = (pascals - var2 / 4096.0) * 6250.0 / var1;
  var1 = bmpCalib.p9 * pascals * pascals / 2147483648.0;
  var2 = pascals * bmpCalib.p8 / 32768.0;
  pascals = pascals + (var1 + var2 + bmpCalib.p7) / 16.0;
  *hectoPascals = pascals / 100.0;
  return true;
}

static void testBmp280() {
  bmpReady = false;
  uint8_t id = 0;
  bmpAddress = I2C_ADDR_BMP280;
  if (!i2cRead(bmpAddress, BMP_REG_ID, &id, 1)) {
    /* SDO selects the address: low gives 0x76, high gives 0x77. */
    bmpAddress = I2C_ADDR_BMP280 ^ 0x01;
    if (!i2cRead(bmpAddress, BMP_REG_ID, &id, 1)) {
      check(false, "bmp280", "no answer at 0x%02X", I2C_ADDR_BMP280);
      return;
    }
    check(false, "bmp280", "answers at 0x%02X instead of 0x%02X: SDO is not held low (R9)",
          bmpAddress, I2C_ADDR_BMP280);
  }
  check(id == 0x58, "bmp280", "chip id 0x%02X (BMP280 is 0x58, a BME280 would be 0x60)", id);

  i2cWrite(bmpAddress, BMP_REG_RESET, 0xB6);
  delay(10);
  uint8_t c[24];
  if (!i2cRead(bmpAddress, BMP_REG_CALIB, c, sizeof(c))) {
    check(false, "bmp280", "calibration read failed");
    return;
  }
  /* The twelve words are little-endian and in the order of the struct. */
  uint16_t words[12];
  for (uint8_t i = 0; i < 12; i++) words[i] = c[2 * i] | c[2 * i + 1] << 8;
  bmpCalib.t1 = words[0];
  bmpCalib.t2 = words[1];
  bmpCalib.t3 = words[2];
  bmpCalib.p1 = words[3];
  bmpCalib.p2 = words[4];
  bmpCalib.p3 = words[5];
  bmpCalib.p4 = words[6];
  bmpCalib.p5 = words[7];
  bmpCalib.p6 = words[8];
  bmpCalib.p7 = words[9];
  bmpCalib.p8 = words[10];
  bmpCalib.p9 = words[11];

  float tempC = 0;
  float hectoPascals = 0;
  if (!bmpMeasure(&tempC, &hectoPascals)) {
    check(false, "bmp280", "conversion failed");
    return;
  }
  check(tempC > 0.0f && tempC < 60.0f, "bmp280 temp", "%.2f C", tempC);
  check(hectoPascals > 600.0f && hectoPascals < 1100.0f, "bmp280 press", "%.2f hPa", hectoPascals);
  bmpReady = true;
}

/* ---- DWM1000 ------------------------------------------------------------ */

static const uint8_t DW_REG_DEV_ID = 0x00;
static const uint8_t DW_REG_EUI = 0x01;
static const uint8_t DW_REG_PANADR = 0x03;
static const uint8_t DW_REG_SYS_MASK = 0x0E;
static const uint8_t DW_REG_SYS_STATUS = 0x0F;
static const uint8_t DW_REG_GPIO = 0x26;
static const uint8_t DW_SUB_GPIO_RAW = 0x28;
static const uint8_t DW_REG_PMSC = 0x36;
static const uint8_t DW_SUB_PMSC_CTRL0_BYTE2 = 0x02; /* bits 16 to 23 */
static const uint8_t DW_PMSC_GPIO_CLOCK_ON = 0x03;   /* GPCE and GPRN */
static const uint32_t DW_DEVICE_ID = 0xDECA0130;
static const uint32_t DW_MASKABLE_EVENTS = 0x3FF7FFFE; /* SYS_MASK without its reserved bits */

/* Until its PLL is locked the DW1000 accepts 3 MHz at most. */
static const uint32_t DW_SPI_HZ = 2000000;
static const SPISettings DW_SPI_SETTINGS(DW_SPI_HZ, MSBFIRST, DW_SPI_MODE);
/* Settings every transfer uses: DW_SPI_SETTINGS unless the module only
 * answers in another SPI mode than DW_SPI_MODE. */
static SPISettings dwSettings = DW_SPI_SETTINGS;

/* "sub" is the sub-address inside the register file, under 128, or -1 for a
 * plain one byte header. */
static void dwTransfer(uint8_t header, uint8_t* buffer, size_t length, bool write, int16_t sub = -1) {
  SPI.beginTransaction(dwSettings);
  digitalWrite(PIN_DW_SS, LOW);
  if (sub < 0) {
    SPI.transfer(header);
  } else {
    SPI.transfer(header | 0x40);
    SPI.transfer((uint8_t)sub);
  }
  for (size_t i = 0; i < length; i++) {
    const uint8_t in = SPI.transfer(write ? buffer[i] : 0x00);
    if (!write) buffer[i] = in;
  }
  digitalWrite(PIN_DW_SS, HIGH);
  SPI.endTransaction();
}

static uint32_t dwRead32(uint8_t reg) {
  uint8_t b[4];
  dwTransfer(reg, b, sizeof(b), false);
  return (uint32_t)b[3] << 24 | (uint32_t)b[2] << 16 | (uint32_t)b[1] << 8 | b[0];
}

static void dwWrite32(uint8_t reg, uint32_t value) {
  uint8_t b[4] = {(uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16), (uint8_t)(value >> 24)};
  dwTransfer(0x80 | reg, b, sizeof(b), true);
}

/* A wrong DEV_ID is read again in the four SPI modes. The DW1000 latches its
 * mode at reset from two of its pins, GPIO5 (SPIPOL) and GPIO6 (SPIPHA), which
 * this board leaves open. Returns the mode that answers correctly and leaves
 * it selected, or -1 with DW_SPI_MODE selected. */
static int8_t dwFindSpiMode() {
  static const uint8_t modes[4] = {SPI_MODE0, SPI_MODE1, SPI_MODE2, SPI_MODE3};
  int8_t working = -1;
  char line[96] = "";
  size_t used = 0;
  for (uint8_t m = 0; m < 4; m++) {
    dwSettings = SPISettings(DW_SPI_HZ, MSBFIRST, modes[m]);
    const uint32_t id = dwRead32(DW_REG_DEV_ID);
    used += snprintf(line + used, sizeof(line) - used, "mode %u 0x%08X  ", m, id);
    if (id == DW_DEVICE_ID && working < 0) working = m;
  }
  info("dwm1000 id", "%s", line);
  dwSettings = working < 0 ? DW_SPI_SETTINGS : SPISettings(DW_SPI_HZ, MSBFIRST, modes[working]);
  return working;
}

static void testDw1000() {
  pinMode(PIN_DW_SS, OUTPUT);
  digitalWrite(PIN_DW_SS, HIGH);
  pinMode(PIN_DW_IRQ, INPUT_PULLDOWN);
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, -1);

  /* RSTN is open drain: pull it low, then release it and let the module
   * raise it by itself. */
  digitalWrite(PIN_DW_RST, LOW);
  pinMode(PIN_DW_RST, OUTPUT);
  delay(2);
  const int resetHeld = digitalRead(PIN_DW_RST);
  pinMode(PIN_DW_RST, INPUT);
  delay(10);
  const int resetReleased = digitalRead(PIN_DW_RST);
  check(resetHeld == LOW && resetReleased == HIGH, "dwm1000 rst",
        "RSTN reads %d while held, %d once released (0 then 1 expected)", resetHeld, resetReleased);

  /* The header of this read is all zeroes, so it proves SCK, MISO and SS only. */
  dwSettings = DW_SPI_SETTINGS;
  const uint32_t deviceId = dwRead32(DW_REG_DEV_ID);
  if (deviceId == DW_DEVICE_ID) {
    check(true, "dwm1000 id", "DEV_ID 0x%08X in SPI mode %u", deviceId, DW_SPI_MODE);
  } else {
    check(false, "dwm1000 id", "DEV_ID 0x%08X in SPI mode %u (expected 0x%08X)", deviceId, DW_SPI_MODE, DW_DEVICE_ID);
    const int8_t mode = dwFindSpiMode();
    if (mode < 0) return;
    info("dwm1000 id", "correct in SPI mode %d, not %u: SPIPOL=%d SPIPHA=%d latched at reset (GPIO5, GPIO6). "
         "The next checks use that mode", mode, DW_SPI_MODE, mode >> 1, mode & 1);

    /* Level of the two strap pins right now, readable once the GPIO block of
     * the DW1000 is clocked and out of reset. */
    uint8_t clocks = 0;
    dwTransfer(DW_REG_PMSC, &clocks, 1, false, DW_SUB_PMSC_CTRL0_BYTE2);
    clocks |= DW_PMSC_GPIO_CLOCK_ON;
    dwTransfer(0x80 | DW_REG_PMSC, &clocks, 1, true, DW_SUB_PMSC_CTRL0_BYTE2);
    delay(2);
    uint8_t raw[4];
    dwTransfer(DW_REG_GPIO, raw, sizeof(raw), false, DW_SUB_GPIO_RAW);
    info("dwm1000 id", "strap pins read now: GPIO5 (SPIPOL) = %d, GPIO6 (SPIPHA) = %d, GPIO_RAW 0x%02X%02X",
         raw[0] >> 5 & 1, raw[0] >> 6 & 1, raw[1], raw[0]);
  }

  /* A write read back proves MOSI as well. PANADR resets to all ones. */
  const uint32_t pattern = 0xC33C5AA5;
  dwWrite32(DW_REG_PANADR, pattern);
  const uint32_t readBack = dwRead32(DW_REG_PANADR);
  dwWrite32(DW_REG_PANADR, 0xFFFFFFFF);
  check(readBack == pattern, "dwm1000 spi", "wrote 0x%08X to PANADR, read 0x%08X", pattern, readBack);

  uint8_t eui[8];
  dwTransfer(DW_REG_EUI, eui, sizeof(eui), false);
  info("dwm1000", "EUI %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X",
       eui[7], eui[6], eui[5], eui[4], eui[3], eui[2], eui[1], eui[0]);

  /* Raise the interrupt line by unmasking an event that is already flagged. */
  const uint32_t status = dwRead32(DW_REG_SYS_STATUS);
  const uint32_t pending = status & DW_MASKABLE_EVENTS;
  if (pending == 0) {
    info("dwm1000 irq", "skipped, no event flagged in SYS_STATUS (0x%08X)", status);
    return;
  }
  const int idle = digitalRead(PIN_DW_IRQ);
  dwWrite32(DW_REG_SYS_MASK, pending & -pending);
  delay(2);
  const int raised = digitalRead(PIN_DW_IRQ);
  dwWrite32(DW_REG_SYS_MASK, 0);
  delay(2);
  const int cleared = digitalRead(PIN_DW_IRQ);
  check(idle == LOW && raised == HIGH && cleared == LOW, "dwm1000 irq",
        "IRQ reads %d idle, %d unmasked, %d masked again (0 1 0 expected), SYS_STATUS 0x%08X",
        idle, raised, cleared, status);
}

/* ---- status LED --------------------------------------------------------- */

static void testLed() {
  neopixelWrite(PIN_LED, LED_LEVEL, 0, 0);
  delay(500);
  neopixelWrite(PIN_LED, 0, LED_LEVEL, 0);
  delay(500);
  neopixelWrite(PIN_LED, 0, 0, LED_LEVEL);
  delay(500);
  neopixelWrite(PIN_LED, 0, 0, 0);
  info("led", "D5 was driven red, green, blue for 0.5 s each: check it by eye");
}

/* ---- radio -------------------------------------------------------------- */

/* A Wi-Fi scan exercises the ESP32 radio and its antenna, and is the heaviest
 * load the board sees without motors, so the 3.3 V rail is watched while it
 * runs. */
static void testRadio() {
  if (radioResetTheBoard) {
    radioResetTheBoard = false;
    check(false, "radio", "the previous scan reset the board (%s): the supply sags under radio load",
          resetReasonName(esp_reset_reason()));
    return;
  }

  float worstCeiling = 0.0f;
  radioGuard = RADIO_GUARD_BUSY;
  const bool started = WiFi.mode(WIFI_STA);
  delay(100);
  int16_t found = WiFi.scanNetworks(true);
  const bool scanning = found == WIFI_SCAN_RUNNING;
  const uint32_t start = millis();
  while (found == WIFI_SCAN_RUNNING && millis() - start < 15000) {
    worstCeiling = fmaxf(worstCeiling, railCeilingVolts());
    delay(5);
    found = WiFi.scanComplete();
    /* The core gives up after 6 s, which a full scan can exceed: once the
     * scan has started, only the timeout of this loop ends the wait. */
    if (scanning && found == WIFI_SCAN_FAILED) found = WIFI_SCAN_RUNNING;
  }
  radioGuard = 0;

  if (found > 0) {
    int strongest = 0;
    for (int i = 1; i < found; i++) {
      if (WiFi.RSSI(i) > WiFi.RSSI(strongest)) strongest = i;
    }
    check(true, "radio", "%d Wi-Fi networks seen, strongest at %d dBm", found, WiFi.RSSI(strongest));
  } else if (found == 0) {
    check(false, "radio", "scan ran but saw no network (antenna?)");
  } else {
    check(false, "radio", "scan %s (Wi-Fi start %s, code %d)",
          found == WIFI_SCAN_RUNNING ? "timed out" : "failed", started ? "ok" : "failed", found);
  }
  checkRail("3v3 in scan", worstCeiling);
  WiFi.scanDelete();
  WiFi.mode(WIFI_OFF);
}

/* ---- sequencing --------------------------------------------------------- */

static void runSelfTest() {
  checkCount = 0;
  failCount = 0;
  Serial.println();
  Serial.println("==== drone_2s self-test ====");
  testChip();
  testSupply();
  testI2cBus();
  testMpu6050();
  testBmp280();
  testDw1000();
  testLed();
  testRadio();
  Serial.printf("==== result: %u checks, %u failed ====\n", checkCount, failCount);
  Serial.println("commands: r = run again, m1..m4 = pulse a motor (battery required)");
  if (failCount == 0) neopixelWrite(PIN_LED, 0, LED_LEVEL, 0);
  else neopixelWrite(PIN_LED, LED_LEVEL, 0, 0);
}

static void printLiveValues() {
  const uint32_t sense = readSenseMilliVolts();
  if (sense >= SENSE_SATURATED_MILLIVOLTS) Serial.print("live: BAT+ sense saturated");
  else Serial.printf("live: BAT+ %.2f V", senseToBatteryVolts(sense));
  uint8_t raw[14];
  if (mpuReady && mpuReadRaw(raw)) {
    const ImuSample s = mpuConvert(raw);
    Serial.printf(" | acc %+.2f %+.2f %+.2f g | gyro %+6.1f %+6.1f %+6.1f deg/s",
                  s.accelG[0], s.accelG[1], s.accelG[2], s.gyroDps[0], s.gyroDps[1], s.gyroDps[2]);
  }
  float tempC;
  float hectoPascals;
  if (bmpReady && bmpMeasure(&tempC, &hectoPascals)) {
    Serial.printf(" | %.2f C %.2f hPa", tempC, hectoPascals);
  }
  Serial.println();
}

static void handleCommand(const String& command) {
  if (command == "r") {
    runSelfTest();
  } else if (command.length() == 2 && command[0] == 'm' && command[1] >= '1' && command[1] <= '4') {
    pulseMotor(command[1] - '1');
  } else if (command.length() > 0) {
    Serial.printf("unknown command \"%s\" (r, m1..m4)\n", command.c_str());
  }
}

void setup() {
  /* Motors first, so the gates are driven low as early as possible. */
  for (uint8_t i = 0; i < 4; i++) {
    ledcSetup(i, MOTOR_PWM_HZ, MOTOR_PWM_BITS);
    ledcAttachPin(MOTOR_PINS[i], i);
    setMotor(i, 0);
  }

  radioResetTheBoard = radioGuard == RADIO_GUARD_BUSY && esp_reset_reason() != ESP_RST_POWERON;
  radioGuard = 0;

  Serial.begin(115200);
  analogSetPinAttenuation(PIN_BAT_LEVEL, ADC_11db);
  delay(300);
  runSelfTest();
}

void loop() {
  static String line;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      handleCommand(line);
      line = "";
    } else if (line.length() < 16) {
      line += c;
    }
  }

  static uint32_t lastLive;
  if (millis() - lastLive >= 1000) {
    lastLive = millis();
    printLiveValues();
  }
}
