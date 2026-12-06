// MDDRC10 one-driver test for ESP32
// Sends RC servo pulses (1000-2000 us at 50 Hz) to both channels of one MDDRC10.
// 1500 us = stop, 2000 us = full one way, 1000 us = full the other way.
//
// Wiring:
//   ESP32 GPIO 18  -> MDDRC10 CH1 signal pin
//   ESP32 GPIO 19  -> MDDRC10 CH2 signal pin
//   ESP32 GND      -> MDDRC10 RC header GND
//   MDDRC10 RC header 5V pin -> NOT CONNECTED
//
// Order: plug the ESP32 into USB first, open Serial Monitor (115200),
// then power the driver so it calibrates on a 1500 us "stop" signal.
//
// Serial commands (Newline line ending):
//   1 1700   channel 1 to 1700 us for 3 s, then back to stop
//   2 1300   channel 2 to 1300 us for 3 s, then back to stop
//   s        stop both now
//   ramp     slow sweep on channel 1: stop -> forward -> stop -> reverse -> stop

const int CH_PIN[2] = {18, 19};
const int FREQ_HZ = 50;
const int RES_BITS = 16;
const uint32_t PERIOD_US = 1000000UL / FREQ_HZ;  // 20000 us
const uint32_t HOLD_MS = 3000;                   // each command runs this long

int currentUs[2] = {1500, 1500};
uint32_t commandUntil = 0;

uint32_t usToDuty(int us) {
  return (uint32_t)((uint64_t)us * ((1UL << RES_BITS) - 1) / PERIOD_US);
}

void setPulse(int ch, int us) {
  us = constrain(us, 1000, 2000);
  currentUs[ch] = us;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(CH_PIN[ch], usToDuty(us));
#else
  ledcWrite(ch, usToDuty(us));
#endif
}

void stopAll() {
  setPulse(0, 1500);
  setPulse(1, 1500);
  commandUntil = 0;
}

void printState() {
  Serial.printf("CH1 = %d us   CH2 = %d us\n", currentUs[0], currentUs[1]);
}

void ramp() {
  Serial.println("Ramp on CH1 (any key to abort)...");
  const int pts[] = {1500, 1600, 1700, 1800, 1900, 2000, 1500,
                     1400, 1300, 1200, 1100, 1000, 1500};
  for (int p : pts) {
    setPulse(0, p);
    printState();
    uint32_t t = millis();
    while (millis() - t < 1000) {
      if (Serial.available()) { stopAll(); Serial.println("Aborted."); return; }
      delay(10);
    }
  }
  stopAll();
  Serial.println("Ramp done.");
}

void setup() {
  // Start the stop pulses before anything else
  for (int ch = 0; ch < 2; ch++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(CH_PIN[ch], FREQ_HZ, RES_BITS);
#else
    ledcSetup(ch, FREQ_HZ, RES_BITS);
    ledcAttachPin(CH_PIN[ch], ch);
#endif
    setPulse(ch, 1500);
  }
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("MDDRC10 test: sending 1500 us (stop) on both channels.");
  Serial.println("Now power the driver. Commands: 1 <us>, 2 <us>, s, ramp");
  printState();
}

void loop() {
  if (commandUntil && millis() > commandUntil) {
    stopAll();
    Serial.println("Timed out -> stop");
    printState();
  }

  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  if (line == "s") {
    stopAll();
  } else if (line == "ramp") {
    ramp();
  } else if ((line.startsWith("1 ") || line.startsWith("2 ")) && line.length() > 2) {
    int ch = line.charAt(0) - '1';
    int us = line.substring(2).toInt();
    if (us < 1000 || us > 2000) {
      Serial.println("Use a value from 1000 to 2000.");
      return;
    }
    setPulse(ch, us);
    commandUntil = millis() + HOLD_MS;
  } else {
    Serial.println("Commands: 1 <us>, 2 <us>, s, ramp");
    return;
  }
  printState();
}
