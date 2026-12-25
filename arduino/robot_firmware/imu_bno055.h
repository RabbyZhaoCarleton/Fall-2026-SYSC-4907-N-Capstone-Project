// imu_bno055.h - driver for the BNO055 IMU (GY-BNO055 board) on the ESP32's I2C bus.
//
// Written for this robot instead of using a library because the usual libraries wait
// (delay) up to a second while the chip starts. Here that would freeze the wheel
// control. This driver is a small state machine: poll() does one short step and returns.
//
// Mode: IMUPLUS. The chip joins its gyroscope and accelerometer itself, 100 times a
// second. The magnetometer stays off: motors and the metal in the Maker Lab would pull
// the heading around. So the heading starts at 0 and drifts slowly; the EKF only uses
// the turn rate, and SLAM corrects the heading.
//
// *** CLOCK STRETCHING ***
// The BNO055 sometimes holds the I2C clock low while it is busy ("clock stretching").
// The ESP32 copes with this only up to a limit, and some boards then return errors or
// garbage. What is done about it here:
//   * one single block read per sample, so there are few chances to stretch,
//   * a short bus timeout, so a stuck bus can't freeze the wheel control,
//   * samples whose quaternion doesn't have length 1 are thrown away,
//   * after 10 failures in a row the chip is reset and set up again.
// If errors still keep showing up, move the IMU to the Raspberry Pi's I2C, or use the
// BNO055's UART mode. The ROS topic stays /imu either way.
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <initializer_list>

struct ImuSample {
  int16_t gyro[3];    // 1/900 rad/s
  int16_t accel[3];   // 1/100 m/s^2, gravity included
  int16_t quat[4];    // w, x, y, z, 1/16384
  uint8_t calib;      // 2 bits each: system, gyro, accel, mag (3 = calibrated)
};

class Bno055 {
 public:
  static const int CALIB_BYTES = 22;
  uint8_t calibData[CALIB_BYTES];     // filled when calibReady becomes true
  bool calibReady = false;

  void begin(int sda, int scl) {
    Wire.begin(sda, scl, 400000);
    Wire.setTimeOut(20);              // ms
    go(ABSENT, 0);
  }

  bool working() const { return errors_ < 10 && (state_ == RUN || state_ == CONFIG); }

  // Ask for the chip's calibration (calibReady turns true shortly after), or give it one.
  void requestCalibration() { wantRead_ = true; }
  void loadCalibration(const uint8_t* data) { memcpy(stored_, data, CALIB_BYTES); haveStored_ = wantLoad_ = true; }

  // Call often. Returns true when it has put a new sample in out.
  bool poll(uint32_t now, ImuSample& out) {
    if ((int32_t)(now - nextMs_) < 0) return false;
    switch (state_) {
      case ABSENT:                                    // look for the chip once a second
        for (uint8_t a : {(uint8_t)0x29, (uint8_t)0x28}) {
          address_ = a;                               // the address depends on the ADR pin
          if (write8(SYS_TRIGGER, 0x20)) { go(BOOT, now + 700); return false; }   // 0x20 = reset
        }
        nextMs_ = now + 1000;
        return false;

      case BOOT: {                                    // the chip needs 650 ms after a reset
        uint8_t id = 0;
        if (!read(CHIP_ID, &id, 1) || id != 0xA0) { go(ABSENT, now + 500); return false; }
        write8(OPR_MODE, MODE_CONFIG);
        go(CONFIG, now + 25);
        return false;
      }

      case CONFIG:                                    // settings can only change in this mode
        if (wantRead_) {
          wantRead_ = false;
          calibReady = read(CALIB_START, calibData, CALIB_BYTES);
        }
        write8(UNIT_SEL, 0x02);                       // m/s^2 and rad/s
        if (haveStored_) writeBlock(CALIB_START, stored_, CALIB_BYTES);
        wantLoad_ = false;
        write8(OPR_MODE, MODE_IMUPLUS);
        errors_ = 0;
        go(RUN, now + 25);
        return false;

      case RUN: {
        nextMs_ += 10;                                // 100 Hz, the chip's own rate
        if ((int32_t)(now - nextMs_) > 50) nextMs_ = now;     // far behind: don't try to catch up
        if (wantRead_ || wantLoad_) { write8(OPR_MODE, MODE_CONFIG); go(CONFIG, now + 25); return false; }
        // Registers 0x08..0x35 in one read: accel, mag, gyro, Euler angles, quaternion,
        // linear acceleration, gravity, temperature, calibration status.
        uint8_t b[0x36 - ACCEL_START];
        if (!read(ACCEL_START, b, sizeof(b)) || !unpack(b, out)) {
          if (++errors_ >= 10) go(ABSENT, now + 100);
          return false;
        }
        errors_ = 0;
        return true;
      }
    }
    return false;
  }

 private:
  enum State { ABSENT, BOOT, CONFIG, RUN };
  static const uint8_t CHIP_ID = 0x00, ACCEL_START = 0x08, UNIT_SEL = 0x3B, OPR_MODE = 0x3D,
                       SYS_TRIGGER = 0x3F, CALIB_START = 0x55;
  static const uint8_t MODE_CONFIG = 0x00, MODE_IMUPLUS = 0x08;

  State state_ = ABSENT;
  uint32_t nextMs_ = 0;
  uint8_t address_ = 0x29;
  int errors_ = 10;
  bool wantRead_ = false, wantLoad_ = false, haveStored_ = false;
  uint8_t stored_[CALIB_BYTES];

  void go(State s, uint32_t when) { state_ = s; nextMs_ = when; }

  static bool unpack(const uint8_t* b, ImuSample& s) {
    auto value = [b](int reg) { int i = reg - ACCEL_START; return (int16_t)(b[i] | (b[i + 1] << 8)); };
    for (int i = 0; i < 3; i++) { s.accel[i] = value(0x08 + 2 * i); s.gyro[i] = value(0x14 + 2 * i); }
    float norm = 0;
    for (int i = 0; i < 4; i++) { s.quat[i] = value(0x20 + 2 * i); norm += (float)s.quat[i] * s.quat[i]; }
    s.calib = b[0x35 - ACCEL_START];
    norm = sqrtf(norm) / 16384.0f;
    return norm > 0.98f && norm < 1.02f;              // also false while the chip still sends zeros
  }

  bool write8(uint8_t reg, uint8_t v) { return writeBlock(reg, &v, 1); }
  bool writeBlock(uint8_t reg, const uint8_t* data, size_t n) {
    Wire.beginTransmission(address_);
    Wire.write(reg);
    Wire.write(data, n);
    return Wire.endTransmission() == 0;
  }
  bool read(uint8_t reg, uint8_t* out, size_t n) {
    Wire.beginTransmission(address_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(address_, (uint8_t)n) != n) return false;
    for (size_t i = 0; i < n; i++) out[i] = (uint8_t)Wire.read();
    return true;
  }
};
