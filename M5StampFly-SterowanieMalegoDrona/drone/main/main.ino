#include <Arduino.h>
#include "imu.hpp"
#include "common.h"
#include "bmi2.h"
#include "bmi270.h"
#include "bmm150.h"
#include "bmm150_defs.h"
#include <esp_now.h>
#include <WiFi.h>
#include <FastLED.h>
#include <Wire.h>
#include <MahonyAHRS.h>
#include <PID_v1.h>

// kod drona - M5StampS3

/*
piny silników
z sch:
L_UP - 5
L_DOWN - 10 
R_UP - 42
R_DOWN - 41

model silników: 716-17600kv

napięcie baterii: 3.7V

adres MAC kontrolera: 24:58:7c:5c:8e:28
adres MAC drona: 48:ca:43:3a:3b:30

I2C adresy i za co odpowiadają:
adres 0x10 - BMM150 - magnetometr
adres 0x29 - VL53L0X - czujnik odległości i światła otoczenia
adres 0x40 - INA3221 - moduł pomiaru napięcia i natężenia
adres 0x76 - BMP280 - barometr
*/

// piny silników
#define L_UP_MOTOR 5
#define L_DOWN_MOTOR 10
#define R_UP_MOTOR 42
#define R_DOWN_MOTOR 41

// kanały PWM silników
#define L_UP 0
#define L_DOWN 1
#define R_UP 2
#define R_DOWN 3

// rodzialczość PWM
#define RES 8

// częstotliwość PWM
#define FREQ 150000

// piny ledów
#define LED_PIN 39

// lkolory ledów
// TODO: sprawdzić czy działa poprawnie
#define RED 0xff0000    // ERROR
#define GREEN 0x00ff00  // zasilanie włączone - wszystko jest OK
#define BLUE 0x0000ff   // włączone silniki

// zmienne PID
// { yaw, pitch, roll }
double yawKp = 2, yawKi = 0, yawKd = 0.005;
double pitchKp = 10, pitchKi = 0, pitchKd = 10;
double rollKp = 0.35, rollKi = 0, rollKd = 0.005;

// zmienne globalne
CRGB led_onboard[2];
int connect_counter = 0;
bool motors_started = false;
double acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, mag_x, mag_y, mag_z;
double mes_rl, mes_yaw, mes_pt;  // do przechowywania przefiltrowanych pomiarów z bmi270
int sampleTime = 125;
double LU_duty, RU_duty, LD_duty, RD_duty;
double yaw_rate, pitch_rate, roll_rate;

// deklaracje funkcji
void onboard_led1(CRGB p, uint8_t state);
void onboard_led2(CRGB p, uint8_t state);
void led_init();
bool init_motors();
void start_motors();
void stop_motors();
void imu_init();
void imu_update();
float imu_get_acc_x();
float imu_get_acc_y();
float imu_get_acc_z();
float imu_get_gyro_x();
float imu_get_gyro_y();
float imu_get_gyro_z();

uint8_t broadcastAddress[] = { 0x24, 0x58, 0x7C, 0x5C, 0x8E, 0x28 };  // adres kontrolera

// zmienne do wysyłania danych
double sendYaw;
double sendThrottle;
double sendRoll;
double sendPitch;
int sendStartMotors;
int sendStopMotors;

// zmienne do otrzymywania danych
double yawReceived;
double throttleReceived;
double rollReceived;
double pitchReceived;
int startMotorsReceived;
int stopMotorsReceived;

// data to send to drone
typedef struct joy_data {
  double yaw;
  double throttle;
  double roll;
  double pitch;
  int startMotors;
  int stopMotors;
} joy_data;

// obiekty/struktury
joy_data DroneReadings;
joy_data JoyStickReadings;
struct bmi2_sens_data imu_data;
esp_now_peer_info_t peerInfo;
Mahony filter;
BMM150 bmm = BMM150();
bmm150_mag_data value_offset;
PID yawPID(&mes_yaw, &yaw_rate, &yawReceived, yawKp, yawKi, yawKd, DIRECT);
PID pitchPID(&mes_pt, &pitch_rate, &pitchReceived, pitchKp, pitchKi, pitchKd, DIRECT);
PID rollPID(&mes_rl, &roll_rate, &rollReceived, rollKp, rollKi, rollKd, DIRECT);

void initESPNOW() {
  if (esp_now_init() != ESP_OK) {
    // error - > restart esp
    ESP.restart();
    return;
  }

  // status wysłanych paczek
  esp_now_register_send_cb(OnDataSent);

  // rejestracja peera
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  // dodanie peera
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    // failed -> restart esp
    ESP.restart();
    return;
  }
  // rejestracja funkcji zwrotnej wywoływanej w czasie otrzymania danych
  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
}

// wywołanie zwrotne gdy dane są wysyłane
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "\n" : "\n");
}

// Cwywołanie zwrotne gdy dane są otrzymane
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  memcpy(&JoyStickReadings, incomingData, sizeof(JoyStickReadings));
  yawReceived = JoyStickReadings.yaw;
  throttleReceived = JoyStickReadings.throttle;
  rollReceived = JoyStickReadings.roll;
  pitchReceived = JoyStickReadings.pitch;
  startMotorsReceived = JoyStickReadings.startMotors;
  stopMotorsReceived = JoyStickReadings.stopMotors;
}

void setup() {
  Serial.begin(115200);
  Wire1.begin(3, 4, 400000UL);
  filter.begin(sampleTime);
  WiFi.mode(WIFI_STA);
  led_init();
  initESPNOW();
  onboard_led1(GREEN, 1);
  onboard_led2(GREEN, 1);
  motors_started = false;
  imu_init();
  bmm.initialize();
  // ustawienie wartości offset bmm150 (sprawdzone eksperymentalnie - możliwa potrzeba dodaktowej kalibracji)
  // wartości podawane przez bmm150 mogą być niedokładne w 100%
  // kod do czujnika lekko zmieniony wzięty z: https://github.com/Seeed-Studio/Grove_3_Axis_Compass_V2.0_BMM150
  // jest tam również instrukcja kalibracji
  value_offset.x = -434;
  value_offset.y = 140;
  value_offset.z = -17;

  yawPID.SetMode(AUTOMATIC);
  pitchPID.SetMode(AUTOMATIC);
  rollPID.SetMode(AUTOMATIC);
}

void loop() {
  // wysyłania wiadomości poprzez ESP-NOW
  esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *)&DroneReadings, sizeof(DroneReadings));

  while (connect_counter == 0) {
    if (result == ESP_OK) {
      connect_counter++;
      if (connect_counter >= 1) {
        onboard_led1(GREEN, 1);
        onboard_led2(GREEN, 1);
      }
    } else {
      onboard_led1(RED, 1);
      onboard_led2(RED, 1);
      connect_counter = 0;
    }
  }

  if (startMotorsReceived == 0) {
    onboard_led1(BLUE, 1);
    onboard_led2(BLUE, 1);
    delay(100);
    motors_started = init_motors();  // zwraca "true"
    stop_motors();
  }

  if (stopMotorsReceived == 0) {
    stop_motors();
    delay(100);
    onboard_led1(GREEN, 1);
    onboard_led2(GREEN, 1);
    motors_started = false;
  }

  if (motors_started == true) {
    fly();
  }

  FastLED.show();
  //delay(2000);
}

void led_init() {
  FastLED.addLeds<WS2812B, LED_PIN, GRB>(led_onboard, 2);
  FastLED.setBrightness(15);
}

// led pod spodem drona
void onboard_led1(CRGB p, uint8_t state) {
  if (state == 1) {
    led_onboard[0] = p;
  } else {
    led_onboard[0] = 0;
  }
  return;
}

// led na górze drona
void onboard_led2(CRGB p, uint8_t state) {
  if (state == 1) {
    led_onboard[1] = p;
  } else {
    led_onboard[1] = 0;
  }
  return;
}

bool init_motors() {
  ledcSetup(L_UP, FREQ, RES);
  ledcSetup(R_UP, FREQ, RES);
  ledcSetup(L_DOWN, FREQ, RES);
  ledcSetup(R_DOWN, FREQ, RES);
  ledcAttachPin(L_UP_MOTOR, L_UP);
  ledcAttachPin(R_UP_MOTOR, R_UP);
  ledcAttachPin(L_DOWN_MOTOR, L_DOWN);
  ledcAttachPin(R_DOWN_MOTOR, R_DOWN);
  return true;
}

void stop_motors() {
  ledcWrite(L_UP, 0);
  ledcWrite(L_DOWN, 0);
  ledcWrite(R_UP, 0);
  ledcWrite(R_DOWN, 0);
}

// główna funkcja służąca to kontroli silników
void fly() {
  if (throttleReceived <= -10 || throttleReceived >= 10) {
    imu_update();
    bmm150_mag_data value;
    bmm.read_mag_data();

    // dane z żyroskopu i akcelerometru
    acc_x = imu_get_acc_x();
    acc_y = imu_get_acc_y();
    acc_z = imu_get_acc_z();
    gyro_x = imu_get_gyro_x();
    gyro_y = imu_get_gyro_y();
    gyro_z = imu_get_gyro_z();

    // dane z magnetometru
    mag_x = bmm.raw_mag_data.raw_datax - value_offset.x;
    mag_y = bmm.raw_mag_data.raw_datay - value_offset.y;
    mag_z = bmm.raw_mag_data.raw_dataz - value_offset.z;

    //Serial.printf("Acc x: %2f\tAcc y: %2f\tAcc z: %2f\tGyro x: %2f\tGyro y: %2f\tGyro z: %2f\tMag x: %2f\tMag y: %2f\tMag z: %2f\n", acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, mag_x, mag_y, mag_z);
    //delay(500);

    filter.update(gyro_x, gyro_x, gyro_z, acc_x, acc_y, acc_z, mag_x, mag_y, mag_z);

    mes_rl = filter.getRoll() * (float)DEG_TO_RAD;
    mes_yaw = filter.getYaw() * (float)DEG_TO_RAD;
    mes_pt = filter.getPitch() * (float)DEG_TO_RAD;

    // Serial.printf("Mes rl: %2f\tMes yaw: %2f\tMes pt: %2f\n", mes_rl, mes_yaw, mes_pt);
    // delay(500);

    if (throttleReceived > 0) throttleReceived += 127;
    else throttleReceived = 127 - abs(throttleReceived);

    if (yawReceived > 40) yawReceived += 127;
    else if (yawReceived < -40) yawReceived = 127 - abs(yawReceived);
    else yawReceived = 0;

    if (pitchReceived > 40) pitchReceived += 127;
    else if (pitchReceived < -40) pitchReceived = 127 - abs(pitchReceived);
    else pitchReceived = 0;

    if (rollReceived > 40) rollReceived += 127;
    else if (rollReceived < -40) rollReceived = 127 - abs(rollReceived);
    else rollReceived = 0;

    yawPID.Compute();
    pitchPID.Compute();
    rollPID.Compute();

    // Serial.print("yaw rate: ");
    // Serial.print(yaw_rate);
    // Serial.print("\tpitch rate: ");
    // Serial.print(pitch_rate);
    // Serial.print("\troll rate: ");
    // Serial.println(roll_rate);
    //delay(2000);

    // yaw_rate = (errors[0] * Kp[0]) + (error_sum[0] * sampleTime * Ki[0]) + (delta_err[0] * Kd[0]);
    // pitch_rate = (errors[1] * Kp[1]) + (error_sum[1] * sampleTime * Ki[1]) + (delta_err[1] * Kd[1]);
    // roll_rate = (errors[2] * Kp[2]) + (error_sum[2] * sampleTime * Ki[2]) + (delta_err[2] * Kd[2]);

    if (yaw_rate == 0 && roll_rate == 0 && pitch_rate == 0) {
      RD_duty = throttleReceived;
      LD_duty = throttleReceived;
      RU_duty = throttleReceived;
      LU_duty = throttleReceived;
    } else {
      RD_duty = (throttleReceived + (roll_rate - pitch_rate - yaw_rate));
      LD_duty = (throttleReceived + (roll_rate - pitch_rate - yaw_rate));
      RU_duty = (throttleReceived + (roll_rate + pitch_rate - yaw_rate));
      LU_duty = (throttleReceived + (roll_rate + pitch_rate - yaw_rate));
    }

    // Serial.print("Rear down: ");
    // Serial.print(RD_duty);
    // Serial.print("\tLeft down: ");
    // Serial.print(LD_duty);
    // Serial.print("\tRear up: ");
    // Serial.print(RU_duty);
    // Serial.print("\tLeft up: ");
    // Serial.println(LU_duty);
    //delay(2000);

    double min_duty = 0.0;
    double max_duty = 220.0;

    if (LU_duty > max_duty) LU_duty = max_duty;
    if (LU_duty < min_duty) LU_duty = min_duty;

    if (RU_duty > max_duty) RU_duty = max_duty;
    if (RU_duty < min_duty) RU_duty = min_duty;

    if (LD_duty > max_duty) LD_duty = max_duty;
    if (LD_duty < min_duty) LD_duty = min_duty;

    if (RD_duty > max_duty) RD_duty = max_duty;
    if (RD_duty < min_duty) RD_duty = min_duty;

    ledcWrite(L_UP, LU_duty);
    ledcWrite(L_DOWN, LD_duty);
    ledcWrite(R_UP, RU_duty);
    ledcWrite(R_DOWN, RD_duty);
  } else {
    stop_motors();
  }
}

void imu_init() {
  int8_t st;
  uint8_t data = 0;

  Serial.printf("Start IMU Initialize!\n\r");

  pinMode(46, OUTPUT);  // pin cs na output
  digitalWrite(46, 1);
  pinMode(12, OUTPUT);  // komunikacja z bmi270
  digitalWrite(12, 1);
  delay(5);
  Serial.printf("SPI Initilize status:%d\n\r", spi_init());

  // BMI270 Init
  bmi270_dev_init();
  st = bmi270_init(pBmi270);
  Serial.printf("#INIT Status:%d\n\r", st);
  if (st != 0) {
    Serial.printf("BMI270 INIT Fail!\n\r");
    while (1)
      ;
  }
  Serial.printf("#Chip ID DEV:%02X\n\r", Bmi270.chip_id);
  Serial.printf("#APP_STATUS:%02X\n\r", Bmi270.aps_status);

  Serial.printf("#INIT_STATUS Read:%d\n\r", bmi2_get_regs(0x21, &data, 1, pBmi270));
  Serial.printf("#INIT_STATUS:%02X\n\r", data);
  // IMU Config
  Serial.printf("#Config Status:%d\n\r", set_accel_gyro_config(pBmi270));
  uint8_t sensor_list[2] = { BMI2_ACCEL, BMI2_GYRO };
  Serial.printf("#Sensor enable Status:%d\n\r", bmi2_sensor_enable(sensor_list, 2, pBmi270));
}

void imu_update() {
  bmi2_get_sensor_data(&imu_data, pBmi270);
}

float imu_get_acc_x() {
  return lsb_to_mps2(imu_data.acc.x, 8.0, 16) / GRAVITY_EARTH;
}

float imu_get_acc_y() {
  return lsb_to_mps2(imu_data.acc.y, 8.0, 16) / GRAVITY_EARTH;
}

float imu_get_acc_z() {
  return lsb_to_mps2(imu_data.acc.z, 8.0, 16) / GRAVITY_EARTH;
}

float imu_get_gyro_x() {
  return lsb_to_rps(imu_data.gyr.x, DPS20002RAD, 16);
}

float imu_get_gyro_y() {
  return lsb_to_rps(imu_data.gyr.y, DPS20002RAD, 16);
}

float imu_get_gyro_z() {
  return lsb_to_rps(imu_data.gyr.z, DPS20002RAD, 16);
}