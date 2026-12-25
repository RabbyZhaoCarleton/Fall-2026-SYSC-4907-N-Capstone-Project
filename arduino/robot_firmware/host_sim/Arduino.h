// A tiny stand-in for the Arduino core, so robot_firmware.ino runs on a PC.
// Only what the firmware uses. The simulated robot behind it is in sim_main.cpp.
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ESP_ARDUINO_VERSION_MAJOR 3
#define IRAM_ATTR
#define HIGH 1
#define LOW 0
#define INPUT 1
#define INPUT_PULLUP 5
#define CHANGE 3
#define digitalPinToInterrupt(p) (p)
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))

uint32_t millis();
void pinMode(int pin, int mode);
int digitalRead(int pin);
void attachInterrupt(int pin, void (*isr)(), int mode);
bool ledcAttach(int pin, uint32_t freq, uint8_t bits);
bool ledcWrite(int pin, uint32_t duty);
uint32_t analogReadMilliVolts(int pin);

struct SimSerial {
  void setTxBufferSize(size_t) {}
  void begin(uint32_t) {}
  int available();
  int read();
  int availableForWrite();
  size_t write(const uint8_t* data, size_t n);
};
extern SimSerial Serial;
