// Stand-in for the Arduino I2C library, connected to a simulated BNO055.
// sim_main.cpp fills in the measurements (simImuUpdate).
#pragma once
#include <stdint.h>
#include <string.h>

struct SimBno055 {
  uint8_t reg[128] = {0xA0};
  bool present = true;
  uint32_t ignoreReads = 0;         // > 0: this many reads fail (a stuck bus)
  void put(int r, double v) { int16_t i = (int16_t)(v < 0 ? v - 0.5 : v + 0.5); memcpy(reg + r, &i, 2); }
};
extern SimBno055 simImu;
void simImuUpdate();

struct SimWire {
  uint8_t addr = 0, buf[64], ptr = 0;
  size_t n = 0;
  int left = 0;
  bool begin(int, int, uint32_t) { return true; }
  void setTimeOut(uint16_t) {}
  void beginTransmission(uint8_t a) { addr = a; n = 0; }
  size_t write(uint8_t v) { buf[n++] = v; return 1; }
  size_t write(const uint8_t* d, size_t k) { memcpy(buf + n, d, k); n += k; return k; }
  uint8_t endTransmission(bool = true) {
    if (!simImu.present || addr != 0x29) return 2;     // no answer
    ptr = buf[0];
    memcpy(simImu.reg + ptr, buf + 1, n - 1);
    return 0;
  }
  uint8_t requestFrom(uint8_t, uint8_t k) {
    if (simImu.ignoreReads) { simImu.ignoreReads--; return 0; }
    simImuUpdate();
    left = k;
    return k;
  }
  int read() { return left-- > 0 ? simImu.reg[ptr++] : -1; }
};
extern SimWire Wire;
