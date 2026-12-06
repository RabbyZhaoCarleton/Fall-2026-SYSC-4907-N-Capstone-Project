// Opti-Mazer turn test: rotate by an angle using the wheel encoders.
// Same wiring and settings as drive_test.ino (all its commands still work).
//
// Power order: ESP32 on USB first (sends 1500 us = stop), THEN plug in the battery.
// Serial Monitor: 115200 baud, "New Line".  Robot ON THE FLOOR for turn tests.
//
// TURN COMMANDS
//   t <deg>        rotate in place: t 90 = 90 deg left (CCW), t -90 = 90 deg right (CW)
//   a <turn>       drive forward while turning for 2 s: a 0.5 = curve left, a -0.5 = curve right
//   ts <speed>     rotation speed for t (default 0.30)
//
// CALIBRATION (do once, in this order)
//   1. cpr:   type z, turn ONE wheel exactly one full turn by hand, type c.
//             That wheel's count = counts per wheel rev.  Then: cpr <that number>
//   2. dims:  measure centre-to-centre of the wheels in mm:
//             front-to-back (wheelbase) and left-to-right (track).  Then: dims <wheelbase> <track>
//   3. k:     mark the floor, type t 360, measure how far it actually turned.
//             Then: k <actual degrees>   (repeat until t 360 lands on the mark)
//   info      print the current calibration
//
// DRIVE COMMANDS (from drive_test): f b l r q e | w <wheel> <speed> | sp <speed> | s | c | z

// ---------------------------------------------------------------- settings
const float MAX_THROTTLE = 0.70;   // 9 V motors on a 3S pack: 9 / 12.6 = 0.71
const float RAMP_PER_S   = 2.0;
const uint32_t MOVE_MS   = 2000;
const int FREQ_HZ = 50, RES_BITS = 16;
const float WHEEL_RADIUS_M = 0.040; // 80 mm mecanum wheels

// calibration (change with cpr / dims / k; defaults are rough guesses)
float countsPerRev   = 1100;        // measure with the cpr step
float wheelbaseMm    = 170;         // front-to-back wheel centres, measure
float trackMm        = 200;         // left-to-right wheel centres, measure
float turnTrim       = 1.0;         // fine correction from the k step

const char* NAME[4]   = {"FL", "RL", "FR", "RR"};
const int   RC_PIN[4] = {18, 19, 16, 17};
const int   ENC_A[4]  = {34, 36, 32, 25};
const int   ENC_B[4]  = {35, 39, 33, 26};
bool motorInvert[4]   = {true, true, false, false};
bool encInvert[4]     = {false, false, false, false};

// ---------------------------------------------------------------- state
volatile long encCount[4] = {0, 0, 0, 0};
float target[4] = {0, 0, 0, 0}, current[4] = {0, 0, 0, 0};
float moveSpeed = 0.30, turnSpeed = 0.30;
uint32_t moveUntil = 0, lastUpdate = 0, lastPrint = 0;
bool moving = false;

// turn-by-angle state
bool turning = false, settling = false;
float turnTargetDeg = 0, lastTurnDeg = 0;
long turnStart[4];
float turnGoalCounts = 0;
uint32_t turnDeadline = 0, settleUntil = 0;

// ---------------------------------------------------------------- encoders
void IRAM_ATTR encISR(int i) {
  bool a = digitalRead(ENC_A[i]), b = digitalRead(ENC_B[i]);
  encCount[i] += (a == b) ? 1 : -1;
}
void IRAM_ATTR isr0() { encISR(0); }
void IRAM_ATTR isr1() { encISR(1); }
void IRAM_ATTR isr2() { encISR(2); }
void IRAM_ATTR isr3() { encISR(3); }
long counts(int i) { return encInvert[i] ? -encCount[i] : encCount[i]; }

// counts each wheel turns per degree of robot rotation (mecanum: wheel travel = angle * (lx + ly))
float countsPerDeg() {
  float lx = wheelbaseMm / 2000.0, ly = trackMm / 2000.0;            // half distances in m
  return countsPerRev * (lx + ly) / (360.0 * WHEEL_RADIUS_M) * turnTrim;
}

// average distance (in counts) all four wheels have turned since the turn started
float turnProgress() {
  float sum = 0;
  for (int i = 0; i < 4; i++) sum += fabs((float)(counts(i) - turnStart[i]));
  return sum / 4.0;
}

// ---------------------------------------------------------------- RC output
uint32_t usToDuty(int us) {
  return (uint32_t)((uint64_t)us * ((1UL << RES_BITS) - 1) / (1000000UL / FREQ_HZ));
}
int speedToUs(float s) {
  s = constrain(s, -1.0f, 1.0f) * MAX_THROTTLE;
  if (fabs(s) < 0.01) return 1500;
  int mag = 36 + (int)(fabs(s) * 399);
  return s > 0 ? 1500 + mag : 1500 - mag;
}
void writeWheel(int i, float s) {
  if (motorInvert[i]) s = -s;
  int us = speedToUs(s);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(RC_PIN[i], usToDuty(us));
#else
  ledcWrite(i, usToDuty(us));
#endif
}
void stopAll() {
  for (int i = 0; i < 4; i++) { target[i] = 0; current[i] = 0; writeWheel(i, 0); }
  moving = false; turning = false; settling = false; moveUntil = 0;
}

// mecanum mixing: vx forward, vy left, w counter-clockwise
void setWheels(float vx, float vy, float w) {
  float fl = vx - vy - w, rl = vx + vy - w, fr = vx + vy + w, rr = vx - vy + w;
  float m = max(max(fabs(fl), fabs(rl)), max(fabs(fr), fabs(rr)));
  if (m > 1.0) { fl /= m; rl /= m; fr /= m; rr /= m; }
  target[0] = fl; target[1] = rl; target[2] = fr; target[3] = rr;
}
void setMove(float vx, float vy, float w) {
  turning = false; settling = false;
  setWheels(vx, vy, w);
  moving = true; moveUntil = millis() + MOVE_MS;
}

void printCounts() {
  Serial.printf("enc  FL %7ld   RL %7ld   FR %7ld   RR %7ld\n", counts(0), counts(1), counts(2), counts(3));
}
void printInfo() {
  Serial.printf("cpr %.0f | wheelbase %.0f mm | track %.0f mm | trim %.3f | %.2f counts per degree | turn speed %.2f\n",
                countsPerRev, wheelbaseMm, trackMm, turnTrim, countsPerDeg(), turnSpeed);
}

void startTurn(float deg) {
  moving = false; settling = false;
  for (int i = 0; i < 4; i++) turnStart[i] = counts(i);
  turnTargetDeg = deg; lastTurnDeg = deg;
  turnGoalCounts = fabs(deg) * countsPerDeg();
  turning = true;
  turnDeadline = millis() + 3000 + (uint32_t)(fabs(deg) * 40);   // safety timeout
  Serial.printf("turning %.0f deg (%s): goal %.0f counts per wheel\n", deg, deg > 0 ? "left/CCW" : "right/CW", turnGoalCounts);
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  for (int i = 0; i < 4; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(RC_PIN[i], FREQ_HZ, RES_BITS);
#else
    ledcSetup(i, FREQ_HZ, RES_BITS);
    ledcAttachPin(RC_PIN[i], i);
#endif
    writeWheel(i, 0);
  }
  for (int i = 0; i < 4; i++) { pinMode(ENC_A[i], INPUT); pinMode(ENC_B[i], INPUT); }
  attachInterrupt(digitalPinToInterrupt(ENC_A[0]), isr0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[1]), isr1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[2]), isr2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[3]), isr3, CHANGE);

  Serial.begin(115200);
  delay(300);
  Serial.println("\nTurn test ready: all wheels at 1500 us (stop). Now plug in the battery.");
  Serial.println("Turn: t <deg> | a <turn> | ts <speed>    Calibrate: cpr <n> | dims <wb> <track> | k <actual> | info");
  printInfo();
  lastUpdate = millis();
}

void loop() {
  uint32_t now = millis();

  // timed moves
  if (moving && now > moveUntil) {
    for (int i = 0; i < 4; i++) target[i] = 0;
    moving = false;
    Serial.println("move done -> stopping");
  }

  // turn-by-angle: full speed, slow down over the last 30%, stop at the goal
  if (turning) {
    float done = turnProgress();
    float remaining = turnGoalCounts - done;
    if (remaining <= 0 || now > turnDeadline) {
      for (int i = 0; i < 4; i++) target[i] = 0;
      turning = false; settling = true; settleUntil = now + 600;
      if (now > turnDeadline) Serial.println("turn TIMED OUT (check wheels / encoders)");
    } else {
      float frac = remaining / turnGoalCounts;
      float s = turnSpeed * (frac < 0.3 ? max(frac / 0.3f, 0.35f) : 1.0f);
      setWheels(0, 0, turnTargetDeg > 0 ? s : -s);
    }
  }
  if (settling && now > settleUntil) {
    settling = false;
    float done = turnProgress();
    float turned = done / countsPerDeg();
    Serial.printf("turn finished: encoders say %.1f deg (asked %.0f). Measure the real angle, then: k <actual>\n",
                  turned, fabs(lastTurnDeg));
    printCounts();
  }

  // ramp outputs at 50 Hz
  if (now - lastUpdate >= 20) {
    float step = RAMP_PER_S * (now - lastUpdate) / 1000.0;
    lastUpdate = now;
    for (int i = 0; i < 4; i++) {
      float d = target[i] - current[i];
      current[i] += constrain(d, -step, step);
      writeWheel(i, current[i]);
    }
  }

  bool spinning = false;
  for (int i = 0; i < 4; i++) if (fabs(current[i]) > 0.001) spinning = true;
  if (spinning && !turning && now - lastPrint >= 250) { lastPrint = now; printCounts(); }

  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  float sp = moveSpeed;
  if      (line == "f") setMove( sp, 0, 0);
  else if (line == "b") setMove(-sp, 0, 0);
  else if (line == "l") setMove(0,  sp, 0);
  else if (line == "r") setMove(0, -sp, 0);
  else if (line == "q") setMove(0, 0,  sp);
  else if (line == "e") setMove(0, 0, -sp);
  else if (line == "s") { stopAll(); Serial.println("stopped"); }
  else if (line == "c") printCounts();
  else if (line == "z") { for (int i = 0; i < 4; i++) encCount[i] = 0; Serial.println("counts zeroed"); }
  else if (line == "info") printInfo();
  else if (line.startsWith("t ")) {
    float deg = line.substring(2).toFloat();
    if (fabs(deg) < 1 || fabs(deg) > 1080) { Serial.println("use: t <degrees>, e.g. t 90 or t -90"); return; }
    startTurn(deg);
  }
  else if (line.startsWith("a ")) {
    float turn = constrain(line.substring(2).toFloat(), -1.0f, 1.0f);
    setMove(sp, 0, sp * turn);
    Serial.printf("arc: forward %.2f, turn %.2f for 2 s\n", sp, sp * turn);
  }
  else if (line.startsWith("ts ")) {
    turnSpeed = constrain(line.substring(3).toFloat(), 0.1f, 1.0f);
    Serial.printf("turn speed = %.2f\n", turnSpeed);
  }
  else if (line.startsWith("sp ")) {
    moveSpeed = constrain(line.substring(3).toFloat(), 0.0f, 1.0f);
    Serial.printf("move speed = %.2f\n", moveSpeed);
  }
  else if (line.startsWith("cpr ")) {
    float v = line.substring(4).toFloat();
    if (v > 10) { countsPerRev = v; turnTrim = 1.0; } else Serial.println("use: cpr <counts per wheel rev>");
    printInfo();
  }
  else if (line.startsWith("dims ")) {
    int s1 = line.indexOf(' ', 5);
    float wb = line.substring(5, s1).toFloat(), tr = line.substring(s1 + 1).toFloat();
    if (s1 > 0 && wb > 50 && tr > 50) { wheelbaseMm = wb; trackMm = tr; turnTrim = 1.0; }
    else Serial.println("use: dims <wheelbase mm> <track mm>");
    printInfo();
  }
  else if (line.startsWith("k ")) {
    float actual = line.substring(2).toFloat();
    if (actual > 1 && fabs(lastTurnDeg) > 1) {
      turnTrim *= fabs(lastTurnDeg) / actual;
      Serial.printf("asked %.0f, turned %.0f -> trim now %.3f\n", fabs(lastTurnDeg), actual, turnTrim);
      printInfo();
    } else Serial.println("do a t <deg> turn first, then: k <actual degrees turned>");
  }
  else if (line.startsWith("w ")) {
    int s1 = line.indexOf(' ', 2);
    int i = line.substring(2, s1).toInt();
    float s = line.substring(s1 + 1).toFloat();
    if (s1 < 0 || i < 0 || i > 3) { Serial.println("use: w <0-3> <speed>"); return; }
    turning = false; settling = false;
    for (int k = 0; k < 4; k++) target[k] = 0;
    target[i] = constrain(s, -1.0f, 1.0f);
    moving = true; moveUntil = now + MOVE_MS;
    Serial.printf("%s at %.2f\n", NAME[i], target[i]);
  }
  else Serial.println("Turn: t a ts | Calibrate: cpr dims k info | Drive: f b l r q e w sp s c z");
}
