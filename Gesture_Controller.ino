/*
  ESP32 4WD ROBOT CAR
  FINAL GESTURE CONTROLLER

  Board: DOIT ESP32 DEVKIT V1
  SDA: GPIO 18
  SCL: GPIO 19
  Communication: ESP-NOW
  Channel: 1
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <atomic>
#include <math.h>

// ==========================================
// HARDWARE SETTINGS
// ==========================================

#define MPU_ADDR 0x68
#define SDA_PIN 18
#define SCL_PIN 19
#define WIFI_CHANNEL 1

// ==========================================
// CAR ESP32 MAC ADDRESS
// ==========================================

#include "LocalConfig.h"

// ==========================================
// GESTURE SETTINGS
// ==========================================

const bool SWAP_AXES = true;
const bool REVERSE_FORWARD = false;
const bool REVERSE_LEFT_RIGHT = true;

const float DEAD_ZONE = 0.26f;
const float SMOOTHING = 0.35f;
const float DIRECTION_MARGIN = 0.08f;
const float MAX_TILT = 0.85f;

// ==========================================
// SPEED SETTINGS
// ==========================================

const uint8_t MIN_PWM = 100;
const uint8_t MAX_PWM = 150;

const unsigned long SEND_INTERVAL = 100;
const unsigned long SENSOR_INTERVAL = 20;

const unsigned long NEUTRAL_TIME = 300;

// ==========================================
// SENSOR VARIABLES
// ==========================================

float neutralY = 0;
float neutralZ = 0;

float smoothY = 0;
float smoothZ = 0;

float ax = 0;
float ay = 0;
float az = 0;

float accelerationG = 0;

bool sensorOK = false;
bool calibrated = false;

// ==========================================
// CONTROL VARIABLES
// ==========================================

char command = 'S';
uint8_t motorPWM = 0;

bool armed = false;
bool stopConfirmed = false;

bool neutralTiming = false;

unsigned long neutralStart = 0;

const char* statusText = "STARTING";

// ==========================================
// COMMUNICATION VARIABLES
// ==========================================

bool radioOK = false;

unsigned long lastSend = 0;
unsigned long lastSensor = 0;
unsigned long lastDisplay = 0;
unsigned long lastRadioRetry = 0;
unsigned long lastSensorRetry = 0;

unsigned long packetSuccess = 0;
unsigned long packetFailed = 0;

int consecutiveFailures = 0;

char lastSent = '?';

std::atomic<int> txState{0};

// 0 = Idle
// 1 = Waiting for callback
// 2 = Successful
// 3 = Failed

// ==========================================
// ESP-NOW CALLBACK
// ==========================================

struct Delivery {

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)

  static void done(
    const esp_now_send_info_t *,
    esp_now_send_status_t result) {

#else

  static void done(
    const uint8_t *,
    esp_now_send_status_t result) {

#endif

    txState.store(
      result == ESP_NOW_SEND_SUCCESS ? 2 : 3
    );
  }
};

// ==========================================
// STOP COMMAND
// ==========================================

void stopCommand(const char* reason) {

  command = 'S';
  motorPWM = 0;

  smoothY = 0;
  smoothZ = 0;

  statusText = reason;
}

// ==========================================
// SAFETY LOCK
// ==========================================

void safetyLock(const char* reason) {

  armed = false;
  stopConfirmed = false;

  neutralTiming = false;

  stopCommand(reason);
}

// ==========================================
// MPU WRITE REGISTER
// ==========================================

bool writeRegister(
  uint8_t reg,
  uint8_t value
) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

// ==========================================
// MPU READ REGISTER
// ==========================================

int readRegister(uint8_t reg) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return -1;
  }

  if (Wire.requestFrom(
        (uint8_t)MPU_ADDR,
        (size_t)1) != 1) {

    return -1;
  }

  return Wire.read();
}

// ==========================================
// SENSOR INITIALIZATION
// ==========================================

bool initializeMPU() {

  Wire.beginTransmission(MPU_ADDR);

  if (Wire.endTransmission() != 0) {

    Serial.println("MPU NOT FOUND");
    return false;
  }

  int id = readRegister(0x75);

  if (id != 0x70 && id != 0x68) {

    Serial.println("MPU ID ERROR");
    return false;
  }

  Serial.print("WHO_AM_I: 0x");
  Serial.println(id, HEX);

  // Wake sensor

  if (!writeRegister(0x6B, 0x00)) {
    return false;
  }

  delay(100);

  // Accelerometer +/-2g

  if (!writeRegister(0x1C, 0x00)) {
    return false;
  }

  delay(200);

  int powerReg = readRegister(0x6B);
  int accelReg = readRegister(0x1C);

  if (powerReg < 0 || accelReg < 0) {
    return false;
  }

  if ((powerReg & 0x40) != 0 ||
      (accelReg & 0x18) != 0) {

    return false;
  }

  Serial.println("MPU INITIALIZED");

  return true;
}

// ==========================================
// READ ACCELEROMETER
// ==========================================

bool readSensor(
  float &x,
  float &y,
  float &z
) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(
        (uint8_t)MPU_ADDR,
        (size_t)6) != 6) {

    return false;
  }

  uint8_t data[6];

  for (int i = 0; i < 6; i++) {
    data[i] = Wire.read();
  }

  int16_t rawX = static_cast<int16_t>(
    (uint16_t(data[0]) << 8) | data[1]);

  int16_t rawY = static_cast<int16_t>(
    (uint16_t(data[2]) << 8) | data[3]);

  int16_t rawZ = static_cast<int16_t>(
    (uint16_t(data[4]) << 8) | data[5]);

  x = rawX / 16384.0f;
  y = rawY / 16384.0f;
  z = rawZ / 16384.0f;

  accelerationG = sqrtf(x*x + y*y + z*z);

  if (accelerationG < 0.05f) {
    return false;
  }

  x /= accelerationG;
  y /= accelerationG;
  z /= accelerationG;

  return true;
}

// ==========================================
// AUTOMATIC CALIBRATION
// ==========================================

bool calibrateMPU() {

  Serial.println();
  Serial.println("KEEP CONTROLLER UPRIGHT");
  Serial.println("CALIBRATING...");

  delay(1500);

  float sumY = 0;
  float sumZ = 0;

  float minY = 1;
  float maxY = -1;

  float minZ = 1;
  float maxZ = -1;

  for (int i = 0; i < 100; i++) {

    float x, y, z;

    if (!readSensor(x, y, z)) {
      return false;
    }

    if (x < 0.90f) {
      return false;
    }

    if (accelerationG < 0.75f ||
        accelerationG > 1.25f) {

      return false;
    }

    sumY += y;
    sumZ += z;

    if (y < minY) minY = y;
    if (y > maxY) maxY = y;

    if (z < minZ) minZ = z;
    if (z > maxZ) maxZ = z;

    delay(20);
  }

  if (maxY - minY > 0.12f ||
      maxZ - minZ > 0.12f) {

    return false;
  }

  neutralY = sumY / 100.0f;
  neutralZ = sumZ / 100.0f;

  Serial.println("CALIBRATION SUCCESSFUL");

  Serial.print("Neutral Y: ");
  Serial.println(neutralY, 3);

  Serial.print("Neutral Z: ");
  Serial.println(neutralZ, 3);

  return true;
}

// ==========================================
// ESP-NOW INITIALIZATION
// ==========================================

bool initializeRadio() {

  if (!WiFi.mode(WIFI_STA)) {
    return false;
  }

  WiFi.setAutoReconnect(false);

  WiFi.disconnect();

  delay(100);

  WiFi.setSleep(false);

  if (esp_wifi_set_channel(
        WIFI_CHANNEL,
        WIFI_SECOND_CHAN_NONE) != ESP_OK) {

    Serial.println("CHANNEL SET FAILED");
    return false;
  }

  if (esp_now_init() != ESP_OK) {

    Serial.println("ESP-NOW INIT FAILED");
    return false;
  }

  if (esp_now_register_send_cb(
        Delivery::done) != ESP_OK) {

    esp_now_deinit();
    return false;
  }

  esp_now_peer_info_t peer = {};

  memcpy(peer.peer_addr, carMAC, 6);

  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {

    Serial.println("PEER ADD FAILED");

    esp_now_deinit();

    return false;
  }

  Serial.println("ESP-NOW READY");

  Serial.print("Glove MAC: ");
  Serial.println(WiFi.macAddress());

  Serial.printf("Car MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                carMAC[0], carMAC[1], carMAC[2], carMAC[3], carMAC[4], carMAC[5]);

  Serial.println("WiFi Channel: 1");

  return true;
}

// ==========================================
// VARIABLE SPEED
// ==========================================

uint8_t calculatePWM(float strength) {

  if (strength <= DEAD_ZONE) {
    return 0;
  }

  float fraction =
    (strength - DEAD_ZONE) /
    (MAX_TILT - DEAD_ZONE);

  fraction = constrain(
    fraction, 0.0f, 1.0f
  );

  return static_cast<uint8_t>(
    MIN_PWM +
    fraction * (MAX_PWM - MIN_PWM)
    + 0.5f
  );
}

// ==========================================
// GESTURE DETECTION
// ==========================================

void detectGesture() {

  // Reject excessive acceleration

  if (accelerationG < 0.75f ||
      accelerationG > 1.25f ||
      ax < -0.15f) {

    safetyLock("MOTION INVALID");

    return;
  }

  float y = ay - neutralY;
  float z = az - neutralZ;

  // Neutral position

  bool neutral =
    fabsf(y) <= DEAD_ZONE &&
    fabsf(z) <= DEAD_ZONE;

  if (neutral) {

    stopCommand("NEUTRAL");

    if (!armed && stopConfirmed &&
        radioOK && consecutiveFailures == 0) {

      if (!neutralTiming) {

        neutralStart = millis();
        neutralTiming = true;
      }

      if (millis() - neutralStart >=
          NEUTRAL_TIME) {

        armed = true;

        Serial.println("GESTURE CONTROL ARMED");
      }
    }

    else if (!armed) {

      neutralTiming = false;
    }

    return;
  }

  neutralTiming = false;

  // Require neutral before driving

  if (!armed) {

    stopCommand("RETURN TO NEUTRAL");
    return;
  }

  // Smoothing

  smoothY =
    (1.0f - SMOOTHING) * smoothY
    + SMOOTHING * y;

  smoothZ =
    (1.0f - SMOOTHING) * smoothZ
    + SMOOTHING * z;

  float forwardAxis =
    SWAP_AXES ? smoothY : smoothZ;

  float turnAxis =
    SWAP_AXES ? smoothZ : smoothY;

  float rawForward = SWAP_AXES ? y : z;
  float rawTurn = SWAP_AXES ? z : y;

  if (REVERSE_FORWARD) {

    forwardAxis = -forwardAxis;
    rawForward = -rawForward;
  }

  if (REVERSE_LEFT_RIGHT) {

    turnAxis = -turnAxis;
    rawTurn = -rawTurn;
  }

  float forwardStrength = fabsf(forwardAxis);
  float turnStrength = fabsf(turnAxis);

  command = 'S';
  motorPWM = 0;

  statusText = "FILTER";

  // Ambiguous diagonal movement

  if (fabsf(fabsf(rawForward) -
            fabsf(rawTurn)) <= DIRECTION_MARGIN) {

    stopCommand("DIAGONAL");
    return;
  }

  // Forward and backward

  if (forwardStrength > DEAD_ZONE &&
      forwardStrength >
      turnStrength + DIRECTION_MARGIN &&
      fabsf(rawForward) > fabsf(rawTurn) &&
      rawForward * forwardAxis > 0) {

    command = forwardAxis > 0 ? 'F' : 'B';

    motorPWM = calculatePWM(forwardStrength);

    statusText = "MOVEMENT";
  }

  // Left and right

  else if (turnStrength > DEAD_ZONE &&
           turnStrength >
           forwardStrength + DIRECTION_MARGIN &&
           fabsf(rawTurn) > fabsf(rawForward) &&
           rawTurn * turnAxis > 0) {

    command = turnAxis > 0 ? 'R' : 'L';

    motorPWM = calculatePWM(turnStrength);

    statusText = "MOVEMENT";
  }
}

// ==========================================
// SENSOR MONITORING
// ==========================================

void updateSensor() {

  if (!sensorOK || !calibrated) {
    return;
  }

  if (millis() - lastSensor < SENSOR_INTERVAL) {
    return;
  }

  lastSensor = millis();

  if (!readSensor(ax, ay, az)) {

    safetyLock("SENSOR ERROR");

    sensorOK = false;

    Serial.println("MPU COMMUNICATION LOST");

    return;
  }

  detectGesture();
}

// ==========================================
// SENSOR RECOVERY
// ==========================================

void recoverSensor() {

  if (sensorOK) {
    return;
  }

  if (millis() - lastSensorRetry < 2000) {
    return;
  }

  lastSensorRetry = millis();

  safetyLock("SENSOR RECOVERY");

  Serial.println("RECONNECTING MPU...");

  sensorOK = initializeMPU();

  if (sensorOK) {

    Serial.println("MPU RECONNECTED");
    Serial.println("RETURN TO NEUTRAL");

    // Keep original calibration after recovery
  }
}

// ==========================================
// TRANSMISSION FAILURE
// ==========================================

void transmissionFailed() {

  packetFailed++;

  consecutiveFailures++;

  if (consecutiveFailures >= 3) {

    safetyLock("CONNECTION LOST");
  }

  if (consecutiveFailures == 1 ||
      consecutiveFailures % 10 == 0) {

    Serial.print("TX FAIL: ");
    Serial.println(consecutiveFailures);
  }
}

// ==========================================
// ESP-NOW TRANSMISSION
// ==========================================

void sendGesture() {

  if (!radioOK) {
    return;
  }

  int state = txState.load();

  // Waiting for callback

  if (state == 1) {

    if (millis() - lastSend >= 300) {

      safetyLock("TRANSMISSION DELAY");
    }

    if (millis() - lastSend >= 1500) {

      Serial.println("RADIO CALLBACK TIMEOUT");

      ESP.restart();
    }

    return;
  }

  // Successful transmission

  if (state == 2) {

    txState.store(0);

    packetSuccess++;

    if (consecutiveFailures >= 3) {

      Serial.println("COMMUNICATION RESTORED");
      Serial.println("RETURN TO NEUTRAL");
    }

    consecutiveFailures = 0;

    if (lastSent == 'S' &&
        sensorOK && calibrated) {

      stopConfirmed = true;
    }
  }

  // Failed transmission

  else if (state == 3) {

    txState.store(0);

    transmissionFailed();
  }

  // Reinitialize after continuous failure

  if (consecutiveFailures >= 30) {

    safetyLock("RADIO RECOVERY");

    Serial.println("REINITIALIZING ESP-NOW");

    esp_now_deinit();

    radioOK = false;

    txState.store(0);

    consecutiveFailures = 0;

    lastSent = '?';
    lastRadioRetry = millis();

    return;
  }

  // Safety check

  if (!sensorOK || !calibrated || !armed) {

    command = 'S';
    motorPWM = 0;
  }

  // Send STOP immediately when possible

  if (lastSent != '?' &&
      millis() - lastSend < SEND_INTERVAL &&
      !(command == 'S' && lastSent != 'S')) {

    return;
  }

  // Packet format compatible with car

  uint8_t packet[2] = {

    static_cast<uint8_t>(command),
    motorPWM
  };

  lastSend = millis();

  lastSent = command;

  txState.store(1);

  esp_err_t result = esp_now_send(
    carMAC,
    packet,
    sizeof(packet)
  );

  if (result != ESP_OK) {

    txState.store(0);

    transmissionFailed();

    Serial.print("SEND ERROR: ");
    Serial.println(esp_err_to_name(result));
  }
}

// ==========================================
// RADIO RECOVERY
// ==========================================

void recoverRadio() {

  if (radioOK) {
    return;
  }

  if (millis() - lastRadioRetry < 2000) {
    return;
  }

  lastRadioRetry = millis();

  safetyLock("RADIO RETRY");

  radioOK = initializeRadio();

  if (radioOK) {

    Serial.println("RADIO REINITIALIZED");
    Serial.println("RETURN TO NEUTRAL");

    lastSent = '?';
  }
}

// ==========================================
// SERIAL MONITOR
// ==========================================

void displayStatus() {

  if (millis() - lastDisplay < 300) {
    return;
  }

  lastDisplay = millis();

  const char* direction = "STOP";

  switch (command) {

    case 'F':
      direction = "FORWARD";
      break;

    case 'B':
      direction = "BACKWARD";
      break;

    case 'L':
      direction = "LEFT";
      break;

    case 'R':
      direction = "RIGHT";
      break;
  }

  Serial.print("Y: ");
  Serial.print(ay, 3);

  Serial.print(" | Z: ");
  Serial.print(az, 3);

  Serial.print(" | Command: ");
  Serial.print(direction);

  Serial.print(" | PWM: ");
  Serial.print(motorPWM);

  Serial.print(" | Armed: ");
  Serial.print(armed);

  Serial.print(" | OK: ");
  Serial.print(packetSuccess);

  Serial.print(" | FAIL: ");
  Serial.print(packetFailed);

  Serial.print(" | ");
  Serial.println(statusText);
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("==============================");
  Serial.println("ESP32 GESTURE CONTROLLER");
  Serial.println("==============================");

  if (!Wire.begin(SDA_PIN, SCL_PIN)) {

    Serial.println("I2C INITIALIZATION FAILED");

    delay(3000);
    ESP.restart();

    return;
  }

  Wire.setClock(100000);

  Wire.setTimeOut(50);

  delay(500);

  // Initialize and calibrate sensor

  while (!calibrated) {

    sensorOK = initializeMPU();

    if (sensorOK) {

      calibrated = calibrateMPU();
    }

    if (!calibrated) {

      Serial.println("CALIBRATION RETRY");

      Serial.println("KEEP CONTROLLER STILL");

      delay(1500);
    }
  }

  // Initialize ESP-NOW

  radioOK = initializeRadio();

  if (!radioOK) {

    Serial.println("RADIO INITIALIZATION FAILED");
  }

  safetyLock("WAITING FOR NEUTRAL");

  Serial.println("==============================");
  Serial.println("GLOVE CONTROLLER STARTED");
  Serial.println("RETURN TO NEUTRAL");
  Serial.println("==============================");
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  updateSensor();

  sendGesture();

  recoverRadio();

  recoverSensor();

  displayStatus();

  delay(2);
}
