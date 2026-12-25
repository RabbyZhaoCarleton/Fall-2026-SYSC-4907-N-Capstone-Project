// robot_firmware - low-level firmware of the maze robot (ESP32 dev board, 30 pins).
//
// What it does
//   * receives body velocities (vx, vy, wz) from the Raspberry Pi over USB serial,
//   * turns them into four wheel speeds (mecanum.h),
//   * holds each wheel at its speed with the encoders (wheel_control.h),
//   * sends the encoder counts back, from which the Pi computes odometry,
//   * sends the IMU's readings (imu_bno055.h),
//   * stops the motors on: emergency stop, 0.5 s without a command, a reversed encoder.
//
// The Pi side is the ROS 2 package esp32_bridge. The messages are in protocol.h.
//
// Upload: Arduino IDE, esp32 board package (2.x or 3.x), board "ESP32 Dev Module".
// Power order: ESP32 on USB first (it sends "stop" pulses), THEN the battery: the
// motor drivers must see a stop pulse when they power up.
//
// Try it without a robot: arduino/robot_firmware/host_sim/README.md.

#include <Arduino.h>
#include "config.h"
#include "protocol.h"
#include "mecanum.h"
#include "wheel_control.h"
#include "imu_bno055.h"

// ================================================================ state
RobotConfig cfg;
bool configured = false;            // true once the Pi has sent its settings

WheelController wheels[NUM_WHEELS];
volatile int32_t encRaw[NUM_WHEELS] = {0, 0, 0, 0};   // counted by the interrupts
int32_t lastRaw[NUM_WHEELS] = {0, 0, 0, 0};
int32_t totalCounts[NUM_WHEELS] = {0, 0, 0, 0};       // with each encoder's sign applied
float wheelRef[NUM_WHEELS] = {0, 0, 0, 0};

float cmdVx = 0, cmdVy = 0, cmdWz = 0;      // what the Pi asked for
float refVx = 0, refVy = 0, refWz = 0;      // the same, limited in acceleration
uint32_t lastCommandMs = 0;
bool commandSeen = false;

int   testWheel = -1;               // M message: this wheel runs open loop
float testThrottle = 0;

Bno055 imu;

bool tuningOutput = false;
uint32_t lastControlMs = 0, lastStatusMs = 0, lastTuningMs = 0, lastHelloMs = 0;

// ================================================================ motors
// Throttle (-1..1) -> servo pulse, skipping the driver's dead band around 1500 us.
int throttleToMicros(float t) {
  t = constrain(t, -1.0f, 1.0f) * MAX_THROTTLE;
  if (fabsf(t) < 0.005f) return PULSE_STOP_US;
  int us = PULSE_DEADBAND_US + (int)(fabsf(t) * PULSE_RANGE_US);
  return t > 0 ? PULSE_STOP_US + us : PULSE_STOP_US - us;
}

void writeMotor(int i, float throttle) {
  int us = throttleToMicros(MOTOR_INVERT[i] ? -throttle : throttle);
  uint32_t duty = (uint32_t)((uint64_t)us * ((1UL << PULSE_RES_BITS) - 1) / (1000000UL / PULSE_FREQ_HZ));
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PIN[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

void setupMotors() {
  for (int i = 0; i < NUM_WHEELS; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MOTOR_PIN[i], PULSE_FREQ_HZ, PULSE_RES_BITS);
#else
    ledcSetup(i, PULSE_FREQ_HZ, PULSE_RES_BITS);
    ledcAttachPin(MOTOR_PIN[i], i);
#endif
    writeMotor(i, 0);
  }
}

// ================================================================ encoders
// Runs on every edge of channel A. A and B are a quarter period apart, so comparing
// them just after an edge of A gives the direction.
void IRAM_ATTR onEncoderEdge(int i) {
  encRaw[i] = encRaw[i] + (digitalRead(ENC_A_PIN[i]) == digitalRead(ENC_B_PIN[i]) ? 1 : -1);
}
void IRAM_ATTR onEncoder0() { onEncoderEdge(0); }
void IRAM_ATTR onEncoder1() { onEncoderEdge(1); }
void IRAM_ATTR onEncoder2() { onEncoderEdge(2); }
void IRAM_ATTR onEncoder3() { onEncoderEdge(3); }

void setupEncoders() {
  void (*isr[NUM_WHEELS])() = {onEncoder0, onEncoder1, onEncoder2, onEncoder3};
  for (int i = 0; i < NUM_WHEELS; i++) {
    pinMode(ENC_A_PIN[i], INPUT);
    pinMode(ENC_B_PIN[i], INPUT);
    attachInterrupt(digitalPinToInterrupt(ENC_A_PIN[i]), isr[i], CHANGE);
  }
}

// ================================================================ serial
void send(const char* body) {
  char line[200];
  size_t n = frameMessage(body, line, sizeof(line));
  // If the Pi isn't reading, drop the message rather than wait: waiting would
  // freeze the control loop.
  if (n && Serial.availableForWrite() >= (int)n) Serial.write((const uint8_t*)line, n);
}

void applyConfig(const float* v) {
  // Refuse settings that would divide by zero or drive the wrong way.
  if (v[0] <= 0.005f || v[1] <= 0.01f || v[2] < 10 || v[3] < 1 || v[4] < 0 || v[5] < 0 ||
      v[6] <= 0 || v[7] <= 0) return;
  for (int i = 0; i < NUM_WHEELS; i++) if (fabsf(v[8 + i]) != 1.0f) return;
  cfg.wheelRadius = v[0]; cfg.halfSum = v[1]; cfg.countsPerRev = v[2]; cfg.fullSpeed = v[3];
  cfg.kp = v[4]; cfg.ki = v[5]; cfg.maxLinAccel = v[6]; cfg.maxAngAccel = v[7];
  for (int i = 0; i < NUM_WHEELS; i++) {
    cfg.encSign[i] = (int)v[8 + i];
    wheels[i].reversed = false;       // the new signs may be the fix; it is checked again anyway
  }
  configured = true;
  send("A,G");
}

void handleMessage(char* body) {
  float v[12];
  int n = parseNumbers(body, v, 12);
  switch (body[0]) {
    case 'V':
      if (n != 3) return;
      cmdVx = v[0]; cmdVy = v[1]; cmdWz = v[2];
      testWheel = -1;
      lastCommandMs = millis(); commandSeen = true;
      break;
    case 'G':
      if (n == 12) applyConfig(v);
      break;
    case 'M':
      if (n != 2 || v[0] < 0 || v[0] >= NUM_WHEELS) return;
      testWheel = (int)v[0];
      testThrottle = constrain(v[1], -1.0f, 1.0f);
      cmdVx = cmdVy = cmdWz = 0;
      lastCommandMs = millis(); commandSeen = true;
      break;
    case 'C':
      for (int i = 0; i < NUM_WHEELS; i++) wheels[i].reversed = false;
      send("A,C");
      break;
    case 'D':
      if (n != 1) return;
      tuningOutput = v[0] != 0;
      send("A,D");
      break;
    case 'K':
      imu.requestCalibration();
      break;
    case 'L': {
      uint8_t data[Bno055::CALIB_BYTES];
      if (body[1] != ',' || !parseHex(body + 2, data, sizeof(data))) return;
      imu.loadCalibration(data);
      send("A,L");
      break;
    }
  }
}

// Collects characters into lines. Never waits (readStringUntil would, for up to a second).
void readSerial() {
  static char line[160];
  static size_t len = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      line[len] = '\0';
      char* body = len ? checkLine(line) : nullptr;
      if (body) handleMessage(body);
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    } else {
      len = 0;                      // far too long: not one of our messages
    }
  }
}

// ================================================================ control
bool estopPressed() { return digitalRead(ESTOP_PIN) == LOW; }
bool commandTimedOut(uint32_t now) { return !commandSeen || now - lastCommandMs > COMMAND_TIMEOUT_MS; }
bool anyReversed() {
  for (int i = 0; i < NUM_WHEELS; i++) if (wheels[i].reversed) return true;
  return false;
}

void motorsOff() {
  refVx = refVy = refWz = 0;
  for (int i = 0; i < NUM_WHEELS; i++) { wheelRef[i] = 0; wheels[i].reset(); writeMotor(i, 0); }
}

void controlStep(uint32_t now, float dt) {
  // 1. Measure all wheels, whatever else happens, so odometry never misses motion.
  for (int i = 0; i < NUM_WHEELS; i++) {
    int32_t raw = encRaw[i];                          // a 32-bit read can't be interrupted halfway
    int32_t delta = (int32_t)((uint32_t)raw - (uint32_t)lastRaw[i]) * cfg.encSign[i];
    lastRaw[i] = raw;
    totalCounts[i] = (int32_t)((uint32_t)totalCounts[i] + (uint32_t)delta);
    wheels[i].measure(delta, cfg.countsPerRev, dt);
  }

  // 2. Reasons to switch the motors off at once.
  if (estopPressed() || anyReversed()) {
    cmdVx = cmdVy = cmdWz = 0; testWheel = -1;       // don't drive off when it is released
    motorsOff();
    return;
  }
  if (commandTimedOut(now)) { cmdVx = cmdVy = cmdWz = 0; testWheel = -1; }   // brakes on the ramp

  // 3. Calibration: one wheel open loop, the others off.
  if (testWheel >= 0) {
    motorsOff();
    writeMotor(testWheel, testThrottle);
    return;
  }

  // 4. Normal driving: ramp the body velocity, split it over the wheels, control each.
  // Ramping the body velocity (not each wheel) keeps the direction right meanwhile.
  refVx = rampTowards(refVx, cmdVx, cfg.maxLinAccel * dt);
  refVy = rampTowards(refVy, cmdVy, cfg.maxLinAccel * dt);
  refWz = rampTowards(refWz, cmdWz, cfg.maxAngAccel * dt);
  bodyToWheels(refVx, refVy, refWz, cfg.wheelRadius, cfg.halfSum, wheelRef);
  limitWheels(wheelRef, 0.9f * cfg.fullSpeed);        // leave 10 % for the PI correction
  for (int i = 0; i < NUM_WHEELS; i++)
    writeMotor(i, wheels[i].update(wheelRef[i], cfg.fullSpeed, cfg.kp, cfg.ki, dt));
}

// ================================================================ reports
void sendEncoders(uint32_t now) {
  char b[96];
  snprintf(b, sizeof(b), "E,%lu,%ld,%ld,%ld,%ld", (unsigned long)now, (long)totalCounts[0],
           (long)totalCounts[1], (long)totalCounts[2], (long)totalCounts[3]);
  send(b);
}

void sendStatus(uint32_t now) {
  uint32_t flags = 0;
  if (estopPressed()) flags |= FLAG_ESTOP;
  if (commandTimedOut(now)) flags |= FLAG_COMMAND_TIMEOUT;
  if (anyReversed()) flags |= FLAG_ENCODER_REVERSED;
  for (int i = 0; i < NUM_WHEELS; i++) if (wheels[i].stalled) flags |= FLAG_WHEEL_STALLED;
  if (!configured) flags |= FLAG_NOT_CONFIGURED;
  if (!imu.working()) flags |= FLAG_IMU_MISSING;
  long mv = 0;
#if BATTERY_ENABLED
  mv = (long)(analogReadMilliVolts(BATTERY_PIN) * BATTERY_DIVIDER);
#endif
  char b[64];
  snprintf(b, sizeof(b), "S,%lu,%lu,%ld", (unsigned long)now, (unsigned long)flags, mv);
  send(b);
}

void pollImu(uint32_t now) {
  ImuSample s;
  char b[120];
  if (imu.poll(now, s)) {
    snprintf(b, sizeof(b), "I,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u", (unsigned long)now,
             s.gyro[0], s.gyro[1], s.gyro[2], s.accel[0], s.accel[1], s.accel[2],
             s.quat[0], s.quat[1], s.quat[2], s.quat[3], s.calib);
    send(b);
  }
  if (imu.calibReady) {
    imu.calibReady = false;
    int n = snprintf(b, sizeof(b), "K,");
    for (uint8_t v : imu.calibData) n += snprintf(b + n, sizeof(b) - n, "%02X", v);
    send(b);
  }
}

void sendTuning(uint32_t now) {
  char b[190];
  int n = snprintf(b, sizeof(b), "T,%lu", (unsigned long)now);
  for (int i = 0; i < NUM_WHEELS; i++) n += snprintf(b + n, sizeof(b) - n, ",%.2f", wheelRef[i]);
  for (int i = 0; i < NUM_WHEELS; i++) n += snprintf(b + n, sizeof(b) - n, ",%.2f", wheels[i].speed);
  for (int i = 0; i < NUM_WHEELS; i++) n += snprintf(b + n, sizeof(b) - n, ",%.3f", wheels[i].throttle);
  send(b);
}

// ================================================================ Arduino entry points
void setup() {
  setupMotors();                       // stop pulses first, before anything else
  setupEncoders();
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  imu.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  Serial.setTxBufferSize(1024);        // must come before begin()
  Serial.begin(SERIAL_BAUD);
  lastControlMs = millis();
}

void loop() {
  readSerial();
  uint32_t now = millis();

  if (now - lastControlMs >= CONTROL_PERIOD_MS) {
    float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;
    controlStep(now, dt);
    sendEncoders(now);
  }
  pollImu(now);
  if (now - lastStatusMs >= STATUS_PERIOD_MS) { lastStatusMs = now; sendStatus(now); }
  if (tuningOutput && now - lastTuningMs >= TUNING_PERIOD_MS) { lastTuningMs = now; sendTuning(now); }
  if (!configured && now - lastHelloMs >= 1000) { lastHelloMs = now; send("H," FIRMWARE_VERSION); }
}
