// config.h - every pin, limit and default of the robot firmware in one place.
//
// Pins are the team's wiring (Encoder_Wiring_Map.pdf, the same as
// arduino/drive_test.ino). Values marked MEASURE are guesses: measure them with
//     ros2 run esp32_bridge wheel_check
// and put the results in esp32_bridge/config/esp32_bridge.yaml. The Raspberry Pi
// sends that file's values to the ESP32 at start-up, so tuning needs no reflash.
// The numbers here are only used until the Pi has sent its own.
#pragma once
#include <stdint.h>

#define FIRMWARE_VERSION "1.0"

// Wheel order used EVERYWHERE (firmware, serial messages, ROS):
//   0 = front left, 1 = front right, 2 = rear left, 3 = rear right
// (drive_test.ino used FL, RL, FR, RR.)
const int NUM_WHEELS = 4;

// ------------------------------------------------------------- serial link
// 460800 baud: the encoder and IMU messages together need about 10 kB/s, which
// would nearly fill a 115200 link (11.5 kB/s).
const uint32_t SERIAL_BAUD = 460800;

// ------------------------------------------------------------- motors
// 2x Cytron MDDRC10. These are R/C drivers: ONE signal wire per motor carrying a
// servo pulse (1000 us = full reverse, 1500 us = stop, 2000 us = full forward),
// not PWM + direction.
const int  MOTOR_PIN[NUM_WHEELS]    = {18, 16, 19, 17};
// The left motors are mounted mirrored: a pulse above 1500 us drives them backwards.
const bool MOTOR_INVERT[NUM_WHEELS] = {true, false, true, false};
const int  PULSE_FREQ_HZ  = 50;     // servo frame rate
const int  PULSE_RES_BITS = 16;
const int  PULSE_STOP_US  = 1500;
const int  PULSE_DEADBAND_US = 36;  // the driver ignores about 1500 +/- 35 us
const int  PULSE_RANGE_US = 399;    // from the edge of the dead band to full throttle
// The motors are rated 9 V but the full 3S pack is 12.6 V: 9 / 12.6 = 0.71.
const float MAX_THROTTLE  = 0.70f;

// ------------------------------------------------------------- encoders
// GPIO 34, 35, 36 and 39 have no internal pull-ups; the encoder boards have their own.
const int ENC_A_PIN[NUM_WHEELS] = {34, 32, 36, 25};
const int ENC_B_PIN[NUM_WHEELS] = {35, 33, 39, 26};

// ------------------------------------------------------------- IMU
// GY-BNO055 on the ESP32's default I2C pins (lidar_bringup/pinout.py).
const int IMU_SDA_PIN = 21;
const int IMU_SCL_PIN = 22;

// ------------------------------------------------------------- safety inputs
// Emergency stop: pressed = LOW. The pull-up makes an unconnected pin read as
// "not pressed", so the firmware also works before the switch is wired. This is
// the software side only; the switch must also cut the motor power itself.
const int ESTOP_PIN = 23;
// Battery voltage through a resistor divider. Off until the divider is wired,
// because an unconnected analog pin reads noise. GPIO 4 can only be read while
// the ESP32's Wi-Fi is off, which it always is here.
#define BATTERY_ENABLED 0
const int   BATTERY_PIN = 4;
const float BATTERY_DIVIDER = 4.9f;   // (R1 + R2) / R2, e.g. 39k and 10k: 12.6 V -> 2.57 V

// ------------------------------------------------------------- timing
const uint32_t CONTROL_PERIOD_MS = 20;    // 50 Hz: a new pulse can only go out every 20 ms anyway
const uint32_t STATUS_PERIOD_MS  = 200;   // 5 Hz
const uint32_t TUNING_PERIOD_MS  = 100;   // 10 Hz, only while tuning output is on
// No velocity command for this long: stop. Covers a crashed Pi or a pulled cable.
const uint32_t COMMAND_TIMEOUT_MS = 500;

// ------------------------------------------------------------- defaults for what the Pi sends
struct RobotConfig {
  float wheelRadius   = 0.040f;   // m, 80 mm mecanum wheels
  float halfSum       = 0.1515f;  // m, (wheelbase + track) / 2 = (0.110 + 0.193) / 2   MEASURE
  float countsPerRev  = 1100.0f;  // encoder counts per wheel turn, A edges only        MEASURE
  float fullSpeed     = 15.0f;    // rad/s of a wheel at throttle 1.0                   MEASURE
  float kp            = 0.03f;    // throttle per rad/s of speed error
  float ki            = 0.15f;    // throttle per rad/s of error per second
  float maxLinAccel   = 1.0f;     // m/s^2; maze_recovery's drive_max_accel must match
  float maxAngAccel   = 6.0f;     // rad/s^2
  int   encSign[NUM_WHEELS] = {1, 1, 1, 1};   // -1 if a wheel counts backwards         MEASURE
};
