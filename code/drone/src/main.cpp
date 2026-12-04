#include <Arduino.h>
#include <ArduinoWebsockets.h>
using namespace websockets;
WebsocketsClient client;
#include <WiFi.h>

#include "config.h"
#include <SPI.h>
#include <LiteLED.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "uwb_tag.h"
#include "Motor.h"

#include <ArduinoJson.h>

Motor motor;

int DISPLAY_VERSION = 3;

float COMPLEMENTARY_FILTER = 0.80;

double throttle = THROTTLE_MINIMUM + 22;
float angle_desired[3] = {0.0, 0.0, 0.0};

float gain_p[3] = {0.8, 0.8, 3};
float gain_i[3] = {0.13, 0.13, 0.02};
float gain_d[3] = {0.05, 0.05, 0};

float filter = 0.9;

#define PITCH 0
#define ROLL 1
#define YAW 2

#define MPU_ADDRESS 0x68

float error_current[3] = {0, 0, 0};
float error_prev[3] = {0, 0, 0};

float pid_current[3] = {0, 0, 0};
float pid_p[3] = {0, 0, 0};
float pid_i[3] = {0, 0, 0};
float pid_d[3] = {0, 0, 0};

float angle_current[3];
float angle_acc[3];
float angle_gyro[3];
float angle_acc_offset[3] = {0.0,0.0,0.0};
float angle_gyro_offset[3] = {0.0,0.0,0.0};

float angle_acc_raw[3];
int16_t angle_gyro_raw[3];

float time_current;
float time_prev;
double time_elapsed;

float rad_to_deg = 180/3.141592654;

float lastCommand = 0;

int sendDataCounter = 0;

Adafruit_BMP280 bmp;

uint32_t altitude_forced = 0;
uint32_t altitude = 0;

bool dataToSend = false;

#define LEN_DATA 16
byte data[LEN_DATA];
uint32_t lastActivity;
uint32_t resetPeriod = 250;
uint16_t replyDelayTimeUS = 3000;

#define LED_TYPE LED_STRIP_WS2812
#define LED_TYPE_IS_RGBW 0
#define LED_GPIO GPIO_NUM_14
#define LED_BRIGHT 30
static const crgb_t L_RED = 0xff0000;
static const crgb_t L_GREEN = 0x00ff00;
static const crgb_t L_BLUE = 0x0000ff;
static const crgb_t L_WHITE = 0xe0e0e0;

LiteLED myLED( LED_TYPE, LED_TYPE_IS_RGBW );

String uniq = "";
uint8_t macBytes[6];

uint8_t battery_pin = 13;

char packetBuffer[800];

int16_t ax, ay, az,gx, gy, gz;

int mean_ax,mean_ay,mean_az,mean_gx,mean_gy,mean_gz,state=0;
int ax_offset,ay_offset,az_offset,gx_offset,gy_offset,gz_offset;

void getMac() {
  WiFi.macAddress(macBytes);
  uniq = String(macBytes[0],HEX) +String(macBytes[1],HEX) +String(macBytes[2],HEX) +String(macBytes[3],HEX) + String(macBytes[4],HEX) + String(macBytes[5],HEX);
}

int16_t AcX,AcY,AcZ,Tmp,GyX,GyY,GyZ;

int newx, newy, newz;
double x, y, z;

#define X 0
#define Y 1
#define Z 2

void setupMpu6050Registers() {
    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1B);
    Wire.write(0x08);
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1C);
    Wire.write(0x10);
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1A);
    Wire.write(0x03);
    Wire.endTransmission();
}

void calculatePid();
void readGyro();
void readAccelerometer();
void filterAngle();
void calculatePid();
void setMotorPids();
void receiveControl();
void setMotorPids();
void sendData2();
void emergencyLanding();
void sendData1(int);
void calibrateAngleOffsets();

void onMessageCallback(WebsocketsMessage message) {
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, message.data());
    if (error) {
      Serial.print(F("deserializeJson() failed: "));
      Serial.println(error.f_str());
      return;
    }

    if (doc["reboot"]) {
      ESP.restart();
    }

    JsonVariant t = doc["t"];
    throttle = throttle + t.as<int>();
    angle_desired[PITCH] = doc["p"];
    angle_desired[ROLL] = doc["r"];
    angle_desired[YAW] = doc["y"];

    int hasSettings = doc["settings"].size();
    if (hasSettings) {
      JsonArray p = doc["settings"]["p"];
      JsonArray i = doc["settings"]["i"];
      JsonArray d = doc["settings"]["d"];
      copyArray(doc["settings"]["p"], pid_p);
      copyArray(doc["settings"]["i"], pid_i);
      copyArray(doc["settings"]["d"], pid_d);
    }
}

void onEventsCallback(WebsocketsEvent event, String data) {
    if(event == WebsocketsEvent::ConnectionOpened) {
        Serial.println("Connnection Opened");
    } else if(event == WebsocketsEvent::ConnectionClosed) {
        Serial.println("Connnection Closed");
    } else if(event == WebsocketsEvent::GotPing) {
        Serial.println("Got a Ping!");
    } else if(event == WebsocketsEvent::GotPong) {
        Serial.println("Got a Pong!");
    }
}


void sendDataToServer(String type, JsonDocument data) {
  JsonDocument doc;
  doc["uniq"] = uniq;
  doc["type"] = type;
  doc["data"] = data;
  
  serializeJson(doc, packetBuffer);
  client.send(packetBuffer);
}

void sendPositionToServer() {
  JsonDocument position;

  position["pitch"] = angle_acc[PITCH];
  position["roll"] = angle_acc[ROLL];
  position["yaw"] = angle_acc[YAW];
  position["throttle"] = throttle;

  sendDataToServer("position", position);
}

#include <ESP32Servo.h>
Servo esc1, esc2, esc3, esc4;

void calibMotor() {
	ESP32PWM::allocateTimer(0);
	ESP32PWM::allocateTimer(1);
	ESP32PWM::allocateTimer(2);
	ESP32PWM::allocateTimer(3);

  esc1.setPeriodHertz(200);
  esc1.attach(25, 1000, 2000);

  esc2.setPeriodHertz(200);
  esc2.attach(26, 1000, 2000);

  esc3.setPeriodHertz(200);
  esc3.attach(27, 1000, 2000);

  esc4.setPeriodHertz(200);
  esc4.attach(32, 1000, 2000);

  esc1.write(0);
  esc2.write(0);
  esc3.write(0);
  esc4.write(0);

  delay(2000);

  esc1.write(255);
  esc2.write(255);
  esc3.write(255);
  esc4.write(255);

  delay(5000);

  esc1.write(10);
  esc2.write(10);
  esc3.write(10);
  esc4.write(10);

  delay(5000);

  esc1.write(0);
  esc2.write(0);
  esc3.write(0);
  esc4.write(0);

  delay(30000);
}

hw_timer_t * timer = NULL;

void IRAM_ATTR timer_isr() {
    dataToSend = true;
}

void setup() {

  Serial.begin(115200);

  myLED.begin( LED_GPIO, 1 );
  myLED.brightness( LED_BRIGHT );

  Wire.begin(21, 22, 400000);
  delay(400);
  setupMpu6050Registers();
  calibrateAngleOffsets();

  pinMode(battery_pin, INPUT_PULLUP);

  getMac();

  uwbTagBegin(macBytes);

  WiFi.begin(SSID, PASSWORD);
  for(int i = 0; i < 10 && WiFi.status() != WL_CONNECTED; i++) {
      myLED.setPixel( 0, L_RED, 1 );
      Serial.print(".");
      delay(1000);
  }

  delay(100);

  client.onMessage(onMessageCallback);
  client.onEvent(onEventsCallback);
  client.connect(SERVER_HOST_NAME);

  delay(100);

  JsonDocument data;
  data["eui"] = uwbTagEui();
  sendDataToServer("drone", data);

  myLED.setPixel( 0, L_GREEN, 1 );

  timer = timerBegin(0, 80, true);
  timerAttachInterrupt(timer, &timer_isr, true);
  timerAlarmWrite(timer, 100 * 1000, true);
  timerAlarmEnable(timer);
}

void loop() {
  time_prev = time_current;
  time_current = millis();
  time_elapsed = (time_current - time_prev) / 1000;

  readGyro();
  readAccelerometer();

  filterAngle();

  calculatePid();

  setMotorPids();

  client.poll();

  if (dataToSend) {
    sendPositionToServer();
    dataToSend = false;
  }
}

void calculatePid() {
  error_prev[PITCH] = error_current[PITCH];
  error_prev[ROLL] = error_current[ROLL];
  error_prev[YAW] = error_current[YAW];

  error_current[PITCH] = angle_current[PITCH] - angle_desired[PITCH];
  error_current[ROLL] = angle_current[ROLL] - angle_desired[ROLL];
  error_current[YAW] = angle_current[YAW] - angle_desired[YAW];

  pid_p[PITCH] = gain_p[PITCH] * error_current[PITCH];
  pid_p[ROLL] = gain_p[ROLL] * error_current[ROLL];
  pid_p[YAW] = gain_p[YAW] * error_current[YAW];

  float pid_d_new[3];

  pid_d_new[PITCH] = gain_d[PITCH] * (error_current[PITCH] - error_prev[PITCH]) / time_elapsed;
  pid_d_new[ROLL] = gain_d[ROLL] * (error_current[ROLL] - error_prev[ROLL]) / time_elapsed;
  pid_d_new[YAW] = gain_d[YAW] * (error_current[YAW] - error_prev[YAW]) / time_elapsed;

  pid_d[PITCH] = filter * pid_d[PITCH] + (1 - filter) * pid_d_new[PITCH];
  pid_d[ROLL] = filter * pid_d[ROLL] + (1 - filter) * pid_d_new[ROLL];
  pid_d[YAW] = filter * pid_d[YAW] + (1 - filter) * pid_d_new[YAW];

  pid_current[PITCH] = pid_p[PITCH] + pid_i[PITCH] + pid_d[PITCH];
  pid_current[ROLL] = pid_p[ROLL] + pid_i[ROLL] + pid_d[ROLL];
  pid_current[YAW] = pid_p[YAW] + pid_i[YAW] + pid_d[YAW];
}

void setMotorPids() {
    motor.frontRight(throttle + pid_current[PITCH] - pid_current[ROLL] - pid_current[YAW]);
    motor.rearRight(throttle - pid_current[PITCH] - pid_current[ROLL] + pid_current[YAW]);
    motor.rearLeft(throttle - pid_current[PITCH] + pid_current[ROLL] - pid_current[YAW]);
    motor.frontLeft(throttle + pid_current[PITCH] + pid_current[ROLL] + pid_current[YAW]);
}

void emergencyLanding() {
  throttle = throttle - 0.25;
      
  angle_desired[0] = 0.0;
  angle_desired[1] = 0.0;
  angle_desired[2] = 0.0;
}

void filterAngle() {
  float angle_new[3];

  angle_new[PITCH] = -(COMPLEMENTARY_FILTER * (-angle_current[PITCH] + angle_gyro[PITCH] * time_elapsed) + (1 - COMPLEMENTARY_FILTER) * angle_acc[PITCH]);
  angle_new[ROLL] = COMPLEMENTARY_FILTER * (angle_current[ROLL] + angle_gyro[ROLL] * time_elapsed) + (1 - COMPLEMENTARY_FILTER) * angle_acc[ROLL];
  angle_new[YAW] = COMPLEMENTARY_FILTER * (angle_current[YAW] + angle_gyro[YAW] * time_elapsed) + (1 - COMPLEMENTARY_FILTER) * angle_acc[YAW];

  float value = 0.5;

  angle_current[PITCH] = value * angle_current[PITCH] + (1 - value) * angle_new[PITCH];
  angle_current[ROLL] = value * angle_current[ROLL] + (1 - value) * angle_new[ROLL];
  angle_current[YAW] = value * angle_current[YAW] + (1 - value) * angle_new[YAW];
}

void readGyro() {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x43);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDRESS, 6, true);

  angle_gyro_raw[PITCH] = Wire.read()<<8|Wire.read();
  angle_gyro_raw[ROLL] = Wire.read()<<8|Wire.read();
  angle_gyro_raw[YAW] = Wire.read()<<8|Wire.read();

  angle_gyro[PITCH] = angle_gyro_raw[PITCH] / 131.0;
  angle_gyro[ROLL] = angle_gyro_raw[ROLL] / 131.0;
  angle_gyro[YAW] = angle_gyro_raw[YAW] / 131.0;

  angle_gyro[PITCH] = angle_gyro[PITCH] - angle_gyro_offset[PITCH];
  angle_gyro[ROLL] = angle_gyro[ROLL] - angle_gyro_offset[ROLL];
  angle_gyro[YAW] = angle_gyro[YAW] - angle_gyro_offset[YAW];
}

void readAccelerometer() {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDRESS, 6, true);

  angle_acc_raw[PITCH] = (Wire.read()<<8|Wire.read()) / 16384.0;
  angle_acc_raw[ROLL] = (Wire.read()<<8|Wire.read()) / 16384.0;
  angle_acc_raw[YAW] = (Wire.read()<<8|Wire.read()) / 16384.0;

  angle_acc[PITCH] = atan(angle_acc_raw[ROLL] / sqrt(pow(angle_acc_raw[PITCH], 2) + pow(angle_acc_raw[YAW], 2))) * rad_to_deg;
  angle_acc[ROLL] = atan(-1 * angle_acc_raw[PITCH] / sqrt(pow(angle_acc_raw[ROLL], 2) + pow(angle_acc_raw[YAW], 2))) * rad_to_deg;
  angle_acc[YAW] = atan(angle_acc_raw[PITCH] / angle_acc_raw[ROLL]);

  angle_acc[PITCH] = angle_acc[PITCH] - angle_acc_offset[PITCH];
  angle_acc[ROLL] = angle_acc[ROLL] - angle_acc_offset[ROLL];
  angle_acc[YAW] = angle_acc[YAW] - angle_acc_offset[YAW];
}

void calibrateAngleOffsets() {
  int num = 200;
  float gyro_avg[3] = {0.0,0.0,0.0};
  float acc_avg[3] = {0.0,0.0,0.0};
  for(int i = 0; i < num; i++){
    readGyro();
    gyro_avg[PITCH] += angle_gyro[PITCH];
    gyro_avg[ROLL] += angle_gyro[ROLL];
    gyro_avg[YAW] += angle_gyro[YAW];
    
    readAccelerometer();
    acc_avg[PITCH] += angle_acc[PITCH];
    acc_avg[ROLL] += angle_acc[ROLL];
    acc_avg[YAW] += angle_acc[YAW];
  }

  angle_gyro_offset[PITCH] = gyro_avg[PITCH] / num;
  angle_gyro_offset[ROLL] = gyro_avg[ROLL] / num;
  angle_gyro_offset[YAW] = gyro_avg[YAW] / num;
  angle_acc_offset[PITCH] = acc_avg[PITCH] / num;
  angle_acc_offset[ROLL] = acc_avg[ROLL] / num;
  angle_acc_offset[YAW] = acc_avg[YAW] / num;
}

void sendData2() {
  Serial.println(throttle + pid_current[PITCH] + pid_current[ROLL] + pid_current[YAW]);
  Serial.println(throttle + pid_current[PITCH] - pid_current[ROLL] - pid_current[YAW]);
  Serial.println(throttle - pid_current[PITCH] - pid_current[ROLL] + pid_current[YAW]);
  Serial.println(throttle - pid_current[PITCH] + pid_current[ROLL] - pid_current[YAW]);
  Serial.println("B2" +
    String(throttle) + "|" + 
    String(angle_current[PITCH]) + "|" + 
    String(angle_current[ROLL]) + "|" + 
    String(angle_current[YAW]) + "|" + 
    String(angle_desired[PITCH]) + "|" +
    String(angle_desired[ROLL]) + "|" +
    String(pid_current[PITCH]) + "|" + 
    String(pid_current[ROLL]) + "|" + 
    String(gain_p[PITCH]) + "|" + 
    String(gain_d[PITCH], 3) + "|" + 
    String(angle_gyro[PITCH], 6) + "|" + 
    String(angle_gyro[ROLL], 6) + "|" +
    String(angle_acc[PITCH], 6) + "|" +
    String(angle_acc[ROLL], 6) + "E");
}
