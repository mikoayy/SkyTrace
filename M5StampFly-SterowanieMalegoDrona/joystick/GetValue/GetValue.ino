#include "AtomJoyStick.h"
#include <esp_now.h>
#include <WiFi.h>
#include <math.h>

/* 
joystick - M5AtomS3

joystick MAC address: 24:58:7c:5c:8e:28
drone MAC address:    48:ca:43:3a:3b:30

Button description for "GetButtonValue" method:
  BUTTON_B - right joystick button
  BUTTON_A - left joystick button
  BUTTON_1 - button "L" - pairing with drone
  BUTTON_2 - button "R" - starting the engines

  Joy1 - left
  Joy2 - right

  0 - button pressed
  1 - button released
*/

AtomJoyStick joystick;

uint8_t broadcastAddress[] = { 0x48, 0xCA, 0x43, 0x3A, 0x3B, 0x30 };  // drone address

// variables to send data
double sendYaw;
double sendThrottle;
double sendRoll;
double sendPitch;
int sendStartMotors;
int sendStopMotors;

// variables to receive data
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

joy_data JoyStickReadings;
joy_data DroneReadings;

esp_now_peer_info_t peerInfo;

void initESPNOW() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("Failed connecting to ESP NOW!");
    ESP.restart();
    return;
  }

  // get the status of Trasnmitted packet
  esp_now_register_send_cb(OnDataSent);

  // Register peer
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  // Add peer
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed adding a peer!");
    ESP.restart();
    return;
  }
  // Register for a callback function that will be called when data is received
  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
}

// callback when data is sent
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("\r\nLast Packet Send Status:\t");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success" : "Delivery Fail");
}

// Callback when data is received
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  memcpy(&DroneReadings, incomingData, sizeof(DroneReadings));
  Serial.print("Bytes received: ");
  Serial.println(len);
  yawReceived = DroneReadings.yaw;
  throttleReceived = DroneReadings.throttle;
  rollReceived = DroneReadings.roll;
  pitchReceived = DroneReadings.pitch;
  startMotorsReceived = DroneReadings.startMotors;
  stopMotorsReceived = DroneReadings.stopMotors;
}

void setup() {
  Serial.begin(115200);

  // if joystick not connected (while programming)
  while (!joystick.begin(&Wire, ATOM_JOYSTICK_ADDR, 38, 39, 400000U)) {
    Serial.println("Couldn't find Atom JoyStick");
    delay(2000);
  }

  WiFi.mode(WIFI_STA);
  initESPNOW();
}

void loop() {
  // battery stats
  // Serial.printf("Atom JoyStick Battery1 ADC:%d\n", joystick.getBattery1ADCValue(_12bit));
  // Serial.printf("Atom JoyStick Battery1 Voltage:%.2fV\n", joystick.getBattery1Voltage());
  // Serial.printf("Atom JoyStick Battery2 ADC:%d\n", joystick.getBattery2ADCValue(_12bit));
  // Serial.printf("Atom JoyStick Battery2 Voltage:%.2fV\n", joystick.getBattery2Voltage());

  // Set values to send
  //-255 - 255
  sendYaw = (2048 - (double)joystick.getJoy1ADCValueX(_12bit)) / 16;
  sendThrottle = (2048 - (double)joystick.getJoy1ADCValueY(_12bit)) / 16;
  sendRoll = (2048 - (double)joystick.getJoy2ADCValueX(_12bit)) / 16;
  sendPitch = (2048 - (double)joystick.getJoy2ADCValueY(_12bit)) / 16;
  sendStartMotors = (double)joystick.getButtonValue(BUTTON_2);
  sendStopMotors = (double)joystick.getButtonValue(BUTTON_1);

  if (sendYaw < 10.00 && sendYaw > -10.00) sendYaw = 0;
  if (sendThrottle < 10.00 && sendThrottle > -10.00) sendThrottle = 0;
  if (sendRoll < 10.00 && sendRoll > -10.00) sendRoll = 0;
  if (sendPitch < 10.00 && sendPitch > -10.00) sendPitch = 0;

  if (sendYaw < -255.00) sendYaw = -255.00;
  if (sendThrottle < -255.00) sendThrottle = -255.00;
  if (sendRoll < -255.00) sendRoll = -255.00;
  if (sendPitch < -255.00) sendPitch = -255.00;

  if (sendYaw > 255.00) sendYaw = 255.00;
  if (sendThrottle > 255.00) sendThrottle = 255.00;
  if (sendRoll > 255.00) sendRoll = 255.00;
  if (sendPitch > 255.00) sendPitch = 255.00;

  // Serial.println(sendYaw);
  // Serial.println(sendThrottle);
  // Serial.println(sendRoll);
  // Serial.println(sendPitch);
  // Serial.println(sendStartMotors);
  // Serial.println(sendStopMotors);
  // Serial.println("////////////////////////////////////////////////////");

  JoyStickReadings.yaw = sendYaw;
  JoyStickReadings.throttle = sendThrottle;
  JoyStickReadings.roll = sendRoll;
  JoyStickReadings.pitch = sendPitch;
  JoyStickReadings.startMotors = sendStartMotors;
  JoyStickReadings.stopMotors = sendStopMotors;

  // Send message via ESP-NOW
  esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *)&JoyStickReadings, sizeof(JoyStickReadings));

  if (result == ESP_OK) {
    Serial.println("Sent with success");
  } else {
    //Serial.println("Error sending the data");
  }
  //delay(2000);
}