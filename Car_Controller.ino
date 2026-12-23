/*
  ESP32 4WD Robot Car - Wi-Fi + MPU6500 ESP-NOW + HC-SR04 + Horn
  Board: DOIT ESP32 DEVKIT V1
  Glove sketch: Gesture_Controller (direction + PWM, channel 1).
  Test with motor power disconnected before enabling physical outputs.
  Horn: GPIO22 -> suitable external driver (e.g. verified TIP122 circuit).
  Do not power an unidentified buzzer until its rating is verified.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_arduino_version.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// ---------------- GPIO assignments ----------------
#define PWMA        25
#define AIN1        26
#define AIN2        27
#define PWMB        14
#define BIN1        32
#define BIN2        33
#define STBY        23
#define MODE_BUTTON 21
#define TRIG_PIN    19
#define ECHO_PIN    18  // Through verified voltage divider
#define BUZZER_PIN  22  // External buzzer driver control

// ---------------- Bench-test / motor settings ----------------
// Enable only after the corresponding dry-run and hardware checks.
const bool MOTOR_OUTPUTS_ENABLED = true;
const bool HORN_OUTPUT_ENABLED = true;
const bool BUZZER_ACTIVE_LOW = false; // TIP122 low-side driver: active HIGH

const bool LEFT_REVERSED = false;
const bool RIGHT_REVERSED = false;

int motorSpeed = 100;
const int GESTURE_PWM_MIN = 100;
const int GESTURE_PWM_MAX = 150;
const int LEGACY_GESTURE_PWM = 100;
int activeSpeed = 0;
int lastLoggedSpeed = 0;

// ---------------- Wireless configuration ----------------
const char* ssid = "ESP32_CAR";
#include "LocalConfig.h"
WebServer server(80);

// ---------------- Mode and safety state ----------------
enum ControlMode { WIFI_CONTROL, GESTURE_CONTROL };
ControlMode currentMode = WIFI_CONTROL;
unsigned long modeVersion = 1;

const unsigned long WIFI_TIMEOUT = 800;
const unsigned long GESTURE_TIMEOUT = 500;
unsigned long lastCommandTime = 0;

char activeCommand = 'S';
bool gestureArmed = false;
bool gestureLinkActive = false;
unsigned long lastGesturePacket = 0;

// ---------------- Mode-button debounce ----------------
bool lastButtonReading = HIGH;
bool stableButtonState = HIGH;
unsigned long debounceTime = 0;
const unsigned long DEBOUNCE_DELAY = 40;

// ---------------- Ultrasonic state ----------------
const float OBSTACLE_STOP = 20.0f;
const float OBSTACLE_CLEAR = 25.0f;
const unsigned long DISTANCE_INTERVAL = 80;
const unsigned long SENSOR_MAX_AGE = 250;
float obstacleDistance = -1;
bool obstacleBlocked = true;
bool forwardReleaseRequired = false;
bool sensorSampled = false;
unsigned long lastDistanceCheck = 0;
unsigned long lastDistanceSample = 0;

// ---------------- Horn state ----------------
const unsigned long HORN_DURATION = 200;
bool hornActive = false;
unsigned long hornStartTime = 0;

// ---------------- ESP-NOW receive queue ----------------
struct GesturePacket {
  char command;
  uint8_t speed;
  unsigned long receivedAt;
};
QueueHandle_t gestureQueue = NULL;

// ---------------- Horn control (no blocking delay) ----------------
void setBuzzer(bool on) {
  // Keep output inactive even when testing the webpage alone.
  bool drive = on && HORN_OUTPUT_ENABLED;
  digitalWrite(BUZZER_PIN,
               drive ? (BUZZER_ACTIVE_LOW ? LOW : HIGH)
                     : (BUZZER_ACTIVE_LOW ? HIGH : LOW));
}

void stopHorn() {
  setBuzzer(false);
  hornActive = false;
}

void startHorn() {
  if (hornActive) return;
  hornActive = true;
  hornStartTime = millis();
  setBuzzer(true);
  Serial.println(HORN_OUTPUT_ENABLED
                 ? "HORN"
                 : "HORN (TEST - physical output disabled)");
}

void updateHorn() {
  if (hornActive && millis() - hornStartTime >= HORN_DURATION) {
    stopHorn();
  }
}

// ---------------- Motor control ----------------
void stopCarMotors() {
  digitalWrite(STBY, LOW);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
  if (activeCommand != 'S') Serial.println("STOP");
  activeCommand = 'S';
  activeSpeed = 0;
  lastLoggedSpeed = 0;
}

bool forwardBlockedNow() {
  return obstacleBlocked || !sensorSampled ||
         millis() - lastDistanceSample > SENSOR_MAX_AGE;
}

// ---------------- Ultrasonic measurement ----------------
void updateObstacleSensor() {
  if (millis() - lastDistanceCheck < DISTANCE_INTERVAL) return;
  lastDistanceCheck = millis();

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Bounded wait, not a fully non-blocking measurement.
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000UL);
  bool previousState = obstacleBlocked;
  float measured = duration * 0.0343f / 2.0f;

  if (duration == 0 || measured > 400.0f) {
    obstacleDistance = -1;
    obstacleBlocked = true;
  } else {
    obstacleDistance = measured;
    if (measured <= OBSTACLE_STOP) obstacleBlocked = true;
    else if (measured >= OBSTACLE_CLEAR) obstacleBlocked = false;
    // Between thresholds, preserve the existing state.
  }
  sensorSampled = true;
  lastDistanceSample = millis();

  if (forwardBlockedNow() && activeCommand == 'F') {
    stopCarMotors();
    forwardReleaseRequired = true;
    Serial.println("STOP - OBSTACLE OR INVALID ECHO");
  }

  if (previousState != obstacleBlocked) {
    Serial.print("Distance: ");
    if (obstacleDistance < 0) Serial.println("Unknown");
    else {
      Serial.print(obstacleDistance, 1);
      Serial.println(" cm");
    }
    Serial.println(obstacleBlocked ? "FORWARD BLOCKED" : "PATH CLEAR");
  }
}

void controlMotor(int pwmPin, int in1, int in2,
                  int direction, int speedValue) {
  if (direction > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, speedValue);
  } else if (direction < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, speedValue);
  } else {
    analogWrite(pwmPin, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}

void moveCar(char command, int requestedSpeed) {
  if (command == 'F' && (forwardBlockedNow() || forwardReleaseRequired)) {
    stopCarMotors();
    forwardReleaseRequired = true;
    return;
  }

  int leftDirection = 0, rightDirection = 0;
  switch (command) {
    case 'F': leftDirection = 1;  rightDirection = 1;  break;
    case 'B': leftDirection = -1; rightDirection = -1; break;
    case 'L': leftDirection = 1; rightDirection = -1;  break;
    case 'R': leftDirection = -1;  rightDirection = 1; break;
    default: stopCarMotors(); return;
  }

  // Stop before reversal. A subsequent held command can request motion.
  if (activeCommand != 'S' && activeCommand != command) {
    stopCarMotors();
    return;
  }

  if (LEFT_REVERSED) leftDirection = -leftDirection;
  if (RIGHT_REVERSED) rightDirection = -rightDirection;
  int speedValue = currentMode == WIFI_CONTROL
      ? constrain(requestedSpeed, 60, 180)
      : constrain(requestedSpeed, GESTURE_PWM_MIN, GESTURE_PWM_MAX);

  // Parallel motor pairs use equal PWM. No correction is required.
  const int RIGHT_SPEED_OFFSET = 0;
  const int maxPWM = currentMode == WIFI_CONTROL ? 180 : GESTURE_PWM_MAX;
  int leftSpeed = speedValue;
  int rightSpeed = speedValue;

  if (command == 'F' || command == 'B') {
    rightSpeed = constrain(speedValue + RIGHT_SPEED_OFFSET, 0, maxPWM);
  }

  if (MOTOR_OUTPUTS_ENABLED) {
    controlMotor(PWMA, AIN1, AIN2, leftDirection, leftSpeed);
    controlMotor(PWMB, BIN1, BIN2, rightDirection, rightSpeed);
    digitalWrite(STBY, HIGH);
  }

  if (activeCommand != command ||
      abs(speedValue - lastLoggedSpeed) >= 5) {
    Serial.print(currentMode == WIFI_CONTROL ? "WIFI: " : "GESTURE: ");
    Serial.print(command);
    Serial.print(" | Left PWM: ");
    Serial.print(leftSpeed);
    Serial.print(" | Right PWM: ");
    Serial.println(rightSpeed);
    lastLoggedSpeed = speedValue;
  }

  activeCommand = command;
  activeSpeed = speedValue;
  lastCommandTime = millis();
}

// ---------------- Physical mode button ----------------
void handleModeButton() {
  bool reading = digitalRead(MODE_BUTTON);
  if (reading != lastButtonReading) debounceTime = millis();

  if (millis() - debounceTime >= DEBOUNCE_DELAY &&
      reading != stableButtonState) {
    stableButtonState = reading;
    if (reading == LOW) {
      stopCarMotors();
      gestureArmed = false;
      gestureLinkActive = false;
      forwardReleaseRequired = false;
      modeVersion++;

      if (gestureQueue != NULL) xQueueReset(gestureQueue);

      if (currentMode == WIFI_CONTROL) {
        currentMode = GESTURE_CONTROL;
        Serial.println("MODE: GESTURE CONTROL");
        Serial.println("Return glove to neutral");
      } else {
        currentMode = WIFI_CONTROL;
        Serial.println("MODE: WIFI CONTROL");
      }
    }
  }
  lastButtonReading = reading;
}

// ---------------- ESP-NOW callback: Arduino ESP32 2.x/3.x ----------------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (info == NULL) return;
  const uint8_t *mac = info->src_addr;
#else
void onReceive(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  // New glove sends two bytes; old glove is accepted at fixed PWM 100.
  if (mac == NULL || data == NULL ||
      (len != 1 && len != 2) || gestureQueue == NULL) return;
  if (memcmp(mac, gloveMAC, 6) != 0) return;

  char command = data[0];
  if (command != 'F' && command != 'B' && command != 'L' &&
      command != 'R' && command != 'S') return;

  GesturePacket packet;
  uint8_t speed = (len == 2) ? data[1] : LEGACY_GESTURE_PWM;
  if (command == 'S') {
    // STOP always means zero, including old one-byte STOP packets.
    speed = 0;
  } else if (speed < GESTURE_PWM_MIN || speed > GESTURE_PWM_MAX) {
    // Reject malformed or out-of-range movement packets.
    return;
  }

  packet.command = command;
  packet.speed = speed;
  packet.receivedAt = millis();
  xQueueOverwrite(gestureQueue, &packet);
}

// ---------------- Gesture processing ----------------
void handleGesture() {
  if (gestureQueue == NULL) return;
  GesturePacket packet;
  if (xQueueReceive(gestureQueue, &packet, 0) != pdTRUE) return;
  if (currentMode != GESTURE_CONTROL) return;

  if (millis() - packet.receivedAt >= GESTURE_TIMEOUT) {
    stopCarMotors();
    gestureArmed = false;
    gestureLinkActive = false;
    return;
  }

  // Require neutral again if packets were interrupted, even at rest.
  if (gestureLinkActive &&
      packet.receivedAt - lastGesturePacket >= GESTURE_TIMEOUT) {
    stopCarMotors();
    gestureArmed = false;
  }

  lastGesturePacket = packet.receivedAt;
  gestureLinkActive = true;

  if (packet.command == 'S') {
    stopCarMotors();
    gestureArmed = true;
    forwardReleaseRequired = false;
    return;
  }

  if (!gestureArmed) return;
  moveCar(packet.command, packet.speed);

  if (activeCommand == packet.command) lastCommandTime = packet.receivedAt;
}

void checkCommandTimeout() {
  unsigned long now = millis();

  if (currentMode == GESTURE_CONTROL && gestureLinkActive &&
      now - lastGesturePacket >= GESTURE_TIMEOUT) {
    stopCarMotors();
    gestureArmed = false;
    gestureLinkActive = false;
    Serial.println("Safety Stop: Gesture Connection Lost");
  }

  unsigned long timeout =
      currentMode == WIFI_CONTROL ? WIFI_TIMEOUT : GESTURE_TIMEOUT;

  if (activeCommand != 'S' && now - lastCommandTime >= timeout) {
    stopCarMotors();
    gestureArmed = false;
    Serial.println("Safety Stop: Command Timeout");
  }

  if (activeCommand == 'F' && forwardBlockedNow()) {
    stopCarMotors();
    forwardReleaseRequired = true;
    Serial.println("STOP - Sensor Unknown or Obstacle");
  }
}

// ---------------- Wi-Fi handlers ----------------
bool validWifiCommand() {
  return currentMode == WIFI_CONTROL &&
         server.hasArg("e") &&
         (unsigned long)server.arg("e").toInt() == modeVersion;
}

void handleWifiMovement(char command) {
  if (!validWifiCommand()) {
    server.send(403, "text/plain", "WiFi Control Disabled");
    return;
  }
  if (command == 'F' && (forwardBlockedNow() || forwardReleaseRequired)) {
    stopCarMotors();
    forwardReleaseRequired = true;
    server.send(409, "text/plain", "Forward Blocked");
    return;
  }
  moveCar(command, motorSpeed);
  server.send(200, "text/plain", "OK");
}

void handleStatus() {
  String json = "{\"wifi\":";
  json += currentMode == WIFI_CONTROL ? "true" : "false";
  json += ",\"epoch\":";
  json += String(modeVersion);
  json += ",\"distance\":";
  float displayDistance =
      (!sensorSampled || millis() - lastDistanceSample > SENSOR_MAX_AGE)
      ? -1.0f : obstacleDistance;
  json += String(displayDistance, 1);
  json += ",\"blocked\":";
  json += forwardBlockedNow() ? "true" : "false";
  json += ",\"releaseRequired\":";
  json += forwardReleaseRequired ? "true" : "false";
  json += ",\"speed\":";
  json += String(motorSpeed);
  json += ",\"activeSpeed\":";
  json += String(activeSpeed);
  json += ",\"motorEnabled\":";
  json += MOTOR_OUTPUTS_ENABLED ? "true" : "false";
  json += ",\"hornEnabled\":";
  json += HORN_OUTPUT_ENABLED ? "true" : "false";
  json += "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// ---------------- Smartphone webpage ----------------
const char WEB_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32 Robot Car</title>
<style>
  * { box-sizing: border-box; }
  body { background: #eeeeee; font-family: Arial, sans-serif;
    text-align: center; margin: 22px 8px; color: #222; }
  h2 { margin: 10px 0 16px; }
  .status { background: white; border-radius: 12px; padding: 13px;
    margin: 0 auto 15px; max-width: 340px; }
  .status h3, .status p { margin: 6px 0; }
  #distance { font-weight: bold; }
  .clear { color: #15803d; }
  .blocked { color: #b91c1c; }
  #testNote { color: #525252; font-size: 13px; }
  button { width: min(29vw, 105px); height: 65px; margin: 5px;
    font-size: 15px; font-weight: bold; border: 0; border-radius: 12px;
    background: #2196f3; color: white; touch-action: none;
    user-select: none; -webkit-user-select: none; }
  button:active { background: #075ca5; }
  button:disabled { background: #9e9e9e; }
  .stop { background: #e53935; }
  .horn { background: #f59e0b; color: #222; width: 165px; height: 50px; }
  .horn:active { background: #d97706; }
  input[type=range] { width: min(75vw, 280px); }
</style>
</head>
<body>
<h2>ESP32 4WD Robot Car</h2>
<div class="status">
  <h3 id="mode">Checking Mode...</h3>
  <p>Distance: <span id="distance">--</span></p>
  <h3 id="obstacle">Checking Sensor...</h3>
  <p id="gestureSpeed" hidden>Gesture PWM: <strong id="gestureValue">0</strong></p>
  <p id="testNote"></p>
</div>
<p>Press and hold to move</p>
<div><button id="forward" disabled>FORWARD</button></div>
<div>
  <button id="left" disabled>LEFT</button>
  <button id="stop" class="stop">STOP</button>
  <button id="right" disabled>RIGHT</button>
</div>
<div><button id="backward" disabled>BACKWARD</button></div>
<div><button id="horn" class="horn">HORN</button></div>
<p>Motor Speed: <span id="speedValue">100</span></p>
<input type="range" id="speed" min="60" max="180" value="100" disabled>

<script>
let timer = null;
let active = null;
let epoch = 0;
let wifiMode = false;
let speedEditing = false;

function send(command) {
  fetch("/" + command + "?e=" + epoch, {cache:"no-store"})
    .catch(() => {});
}

function stopHold() {
  if (timer !== null) {
    clearInterval(timer);
    timer = null;
  }
  if (active !== null) {
    active = null;
    send("S");
  }
}

function setupButton(id, command) {
  const button = document.getElementById(id);
  button.onpointerdown = event => {
    event.preventDefault();
    if (!wifiMode) return;
    stopHold();
    if (button.setPointerCapture) button.setPointerCapture(event.pointerId);
    active = command;
    send(command);
    timer = setInterval(() => {
      if (active !== null) send(active);
    }, 250);
  };
  button.onpointerup = stopHold;
  button.onpointercancel = stopHold;
  button.onlostpointercapture = stopHold;
}

function setMovementEnabled(enabled) {
  ["forward","backward","left","right","speed"].forEach(id => {
    document.getElementById(id).disabled = !enabled;
  });
}

async function updateStatus() {
  try {
    const response = await fetch("/status", {cache:"no-store"});
    if (!response.ok) throw new Error("Status unavailable");
    const data = await response.json();

    if (epoch !== data.epoch || !data.wifi) stopHold();
    epoch = data.epoch;
    wifiMode = data.wifi;
    document.getElementById("mode").textContent =
        wifiMode ? "Wi-Fi Mode" : "Gesture Mode";
    document.getElementById("distance").textContent =
        data.distance < 0 ? "Unknown" : data.distance.toFixed(1) + " cm";
    const obstacle = document.getElementById("obstacle");

    if (data.blocked) {
      obstacle.textContent = data.distance < 0
          ? "SENSOR UNKNOWN - FORWARD BLOCKED" : "OBSTACLE DETECTED";
      obstacle.className = "blocked";
    } else if (data.releaseRequired) {
      obstacle.textContent = "PATH CLEAR - RELEASE CONTROL";
      obstacle.className = "blocked";
    } else {
      obstacle.textContent = "PATH CLEAR";
      obstacle.className = "clear";
    }

    const notes = [];
    if (!data.motorEnabled) notes.push("Motor test mode");
    if (!data.hornEnabled) notes.push("Horn test mode");
    document.getElementById("testNote").textContent = notes.join(" | ");
    setMovementEnabled(wifiMode);
    document.getElementById("gestureSpeed").hidden = wifiMode;
    document.getElementById("gestureValue").textContent = data.activeSpeed;

    if (!speedEditing) {
      document.getElementById("speed").value = data.speed;
      document.getElementById("speedValue").textContent = data.speed;
    }
  } catch (error) {
    wifiMode = false;
    stopHold();
    document.getElementById("mode").textContent = "Connection Lost";
    document.getElementById("gestureValue").textContent = "--";
    setMovementEnabled(false);
  }
}

setupButton("forward", "F");
setupButton("backward", "B");
setupButton("left", "L");
setupButton("right", "R");

document.getElementById("stop").onpointerdown = event => {
  event.preventDefault();
  stopHold();
  send("S");
};

document.getElementById("horn").onclick = () => {
  fetch("/H", {method:"POST", cache:"no-store"}).catch(() => {});
};

const speedControl = document.getElementById("speed");
speedControl.onpointerdown = () => { speedEditing = true; };
speedControl.onpointerup = () => { speedEditing = false; };
speedControl.onpointercancel = () => { speedEditing = false; };
speedControl.onblur = () => { speedEditing = false; };
speedControl.oninput = function() {
  document.getElementById("speedValue").textContent = this.value;
  fetch("/V?value=" + this.value + "&e=" + epoch, {cache:"no-store"})
    .catch(() => {});
};

window.addEventListener("blur", stopHold);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) stopHold();
});

async function pollStatus() {
  await updateStatus();
  setTimeout(pollStatus, 300);
}
pollStatus();
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html", WEB_PAGE);
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  stopCarMotors();

  pinMode(MODE_BUTTON, INPUT_PULLUP);
  lastButtonReading = stableButtonState = digitalRead(MODE_BUTTON);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  pinMode(BUZZER_PIN, OUTPUT);
  stopHorn();

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  if (!WiFi.softAP(ssid, password, 1, false, 4)) {
    Serial.println("WIFI AP FAILED");
    while (true) delay(1000);
  }

  gestureQueue = xQueueCreate(1, sizeof(GesturePacket));
  if (gestureQueue != NULL && esp_now_init() == ESP_OK) {
    Serial.println(esp_now_register_recv_cb(onReceive) == ESP_OK
                   ? "ESP-NOW Ready" : "ESP-NOW Callback Failed");
  } else {
    Serial.println("ESP-NOW Initialization Failed");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/F", HTTP_GET, []() { handleWifiMovement('F'); });
  server.on("/B", HTTP_GET, []() { handleWifiMovement('B'); });
  server.on("/L", HTTP_GET, []() { handleWifiMovement('L'); });
  server.on("/R", HTTP_GET, []() { handleWifiMovement('R'); });

  // STOP and HORN are available in both control modes.
  server.on("/S", HTTP_GET, []() {
    stopCarMotors();
    stopHorn();
    gestureArmed = false;
    forwardReleaseRequired = false;
    server.send(200, "text/plain", "STOP");
  });

  server.on("/H", HTTP_POST, []() {
    startHorn();
    server.send(200, "text/plain", HORN_OUTPUT_ENABLED ? "Horn" : "Horn Test");
  });

  server.on("/V", HTTP_GET, []() {
    if (!validWifiCommand()) {
      server.send(403, "text/plain", "Disabled");
      return;
    }
    if (server.hasArg("value")) {
      motorSpeed = constrain(server.arg("value").toInt(), 60, 180);
    }
    server.send(200, "text/plain", "Speed Updated");
  });

  server.on("/status", HTTP_GET, handleStatus);
  server.onNotFound([]() { server.send(404, "text/plain", "Not Found"); });
  server.begin();

  Serial.println("ESP32 ROBOT CAR READY");
  Serial.println("MODE: WIFI CONTROL");
  Serial.print("IP Address: ");
  Serial.println(WiFi.softAPIP());
  Serial.print("Car AP MAC: ");
  Serial.println(WiFi.softAPmacAddress());
  Serial.println("Ultrasonic Sensor Ready");
  Serial.println("Horn Button Ready");
  if (!MOTOR_OUTPUTS_ENABLED) Serial.println("TEST MODE - MOTORS DISABLED");
  if (!HORN_OUTPUT_ENABLED) Serial.println("TEST MODE - HORN OUTPUT DISABLED");
}

// ---------------- Fast main loop ----------------
void loop() {
  updateHorn();
  handleModeButton();
  checkCommandTimeout();
  updateObstacleSensor();
  checkCommandTimeout();
  handleGesture();
  server.handleClient();
  updateHorn();
  checkCommandTimeout();
  delay(2);
}
