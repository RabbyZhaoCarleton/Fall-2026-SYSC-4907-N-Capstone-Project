// Opti-Mazer drive test: 4 wheels, 2x Cytron MDDRC10 (RC input), ESP32 30-pin
// Sends RC pulses to all four wheels, reads all four encoders, prints counts.
//
// Pins (from Encoder_Wiring_Map.pdf):
//   RC signal:  FL 18 (L RC1)   RL 19 (L RC2)   FR 16 (R RC1)   RR 17 (R RC2)
//   Encoder A/B: FL 34/35   RL 36/39   FR 32/33   RR 25/26
//   Encoder VCC (yellow) -> 3V3 bus, GND (white) -> GND bus
//
// Power order: ESP32 on USB first (it sends 1500 us = stop), THEN plug in the battery.
// Serial Monitor: 115200 baud, "New Line".
//
// Commands (each move runs for 2 s, then stops by itself):
//   f / b        forward / backward
//   l / r        strafe left / right
//   q / e        rotate left (CCW) / right (CW)
//   w <i> <s>    one wheel only: i = 0 FL, 1 RL, 2 FR, 3 RR; s = -1.0 .. 1.0
//   sp <s>       set move speed (default 0.30, max 1.0)
//   s            stop now
//   c            print encoder counts      z   zero the counts

// ---------------------------------------------------------------- settings
const float MAX_THROTTLE = 0.70;   // 9 V motors on a 3S pack: 9 / 12.6 = 0.71
const float RAMP_PER_S   = 2.0;    // how fast speed may change (full scale per second)
const uint32_t MOVE_MS   = 2000;   // each move auto-stops after this long
const int FREQ_HZ = 50, RES_BITS = 16;

// wheel order: 0 FL, 1 RL, 2 FR, 3 RR
const char* NAME[4]     = {"FL", "RL", "FR", "RR"};
const int   RC_PIN[4]   = {18, 19, 16, 17};
const int   ENC_A[4]    = {34, 36, 32, 25};
const int   ENC_B[4]    = {35, 39, 33, 26};
bool motorInvert[4]     = {true, true, false, false};   // left side: 1600 us = reverse
bool encInvert[4]       = {false, false, false, false}; // flip if a count runs backwards

// ---------------------------------------------------------------- state
volatile long encCount[4] = {0, 0, 0, 0};
float target[4] = {0, 0, 0, 0}, current[4] = {0, 0, 0, 0};
float moveSpeed = 0.30;
uint32_t moveUntil = 0, lastUpdate = 0, lastPrint = 0;
bool moving = false;

// ---------------------------------------------------------------- encoders (x2 decoding on A)
void IRAM_ATTR encISR(int i) {
  bool a = digitalRead(ENC_A[i]), b = digitalRead(ENC_B[i]);
  encCount[i] += (a == b) ? 1 : -1;
}
void IRAM_ATTR isr0() { encISR(0); }
void IRAM_ATTR isr1() { encISR(1); }
void IRAM_ATTR isr2() { encISR(2); }
void IRAM_ATTR isr3() { encISR(3); }

long counts(int i) { return encInvert[i] ? -encCount[i] : encCount[i]; }

// ---------------------------------------------------------------- RC output
uint32_t usToDuty(int us) {
  return (uint32_t)((uint64_t)us * ((1UL << RES_BITS) - 1) / (1000000UL / FREQ_HZ));
}

// speed -1..1 -> pulse, with dead-band compensation (1500 +/- 35 us) and throttle cap
int speedToUs(float s) {
  s = constrain(s, -1.0f, 1.0f) * MAX_THROTTLE;
  if (fabs(s) < 0.01) return 1500;
  int mag = 36 + (int)(fabs(s) * 399);          // 1536..1935 at full scale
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
  moving = false; moveUntil = 0;
}

// mecanum mixing: vx forward, vy left, w counter-clockwise
void setMove(float vx, float vy, float w) {
  float fl = vx - vy - w, rl = vx + vy - w, fr = vx + vy + w, rr = vx - vy + w;
  float m = max(max(fabs(fl), fabs(rl)), max(fabs(fr), fabs(rr)));
  if (m > 1.0) { fl /= m; rl /= m; fr /= m; rr /= m; }
  target[0] = fl; target[1] = rl; target[2] = fr; target[3] = rr;
  moving = true; moveUntil = millis() + MOVE_MS;
}

void printCounts() {
  Serial.printf("enc  FL %7ld   RL %7ld   FR %7ld   RR %7ld\n", counts(0), counts(1), counts(2), counts(3));
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  for (int i = 0; i < 4; i++) {          // stop pulses first, before anything else
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(RC_PIN[i], FREQ_HZ, RES_BITS);
#else
    ledcSetup(i, FREQ_HZ, RES_BITS);
    ledcAttachPin(RC_PIN[i], i);
#endif
    writeWheel(i, 0);
  }
  for (int i = 0; i < 4; i++) {          // encoder boards have their own pull-ups
    pinMode(ENC_A[i], INPUT);
    pinMode(ENC_B[i], INPUT);
  }
  attachInterrupt(digitalPinToInterrupt(ENC_A[0]), isr0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[1]), isr1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[2]), isr2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[3]), isr3, CHANGE);

  Serial.begin(115200);
  delay(300);
  Serial.println("\nDrive test ready: all wheels at 1500 us (stop). Now plug in the battery.");
  Serial.println("Commands: f b l r q e | w <wheel> <speed> | sp <speed> | s | c | z");
  lastUpdate = millis();
}

void loop() {
  uint32_t now = millis();

  if (moving && now > moveUntil) {
    for (int i = 0; i < 4; i++) target[i] = 0;
    moving = false;
    Serial.println("move done -> stopping");
  }

  if (now - lastUpdate >= 20) {          // ramp at 50 Hz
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
  if (spinning && now - lastPrint >= 250) { lastPrint = now; printCounts(); }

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
  else if (line.startsWith("sp ")) {
    moveSpeed = constrain(line.substring(3).toFloat(), 0.0f, 1.0f);
    Serial.printf("move speed = %.2f\n", moveSpeed);
  }
  else if (line.startsWith("w ")) {
    int sp1 = line.indexOf(' ', 2);
    int i = line.substring(2, sp1).toInt();
    float s = line.substring(sp1 + 1).toFloat();
    if (sp1 < 0 || i < 0 || i > 3) { Serial.println("use: w <0-3> <speed>"); return; }
    for (int k = 0; k < 4; k++) target[k] = 0;
    target[i] = constrain(s, -1.0f, 1.0f);
    moving = true; moveUntil = now + MOVE_MS;
    Serial.printf("%s at %.2f\n", NAME[i], target[i]);
  }
  else Serial.println("Commands: f b l r q e | w <wheel> <speed> | sp <speed> | s | c | z");
}
