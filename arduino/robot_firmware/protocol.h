// protocol.h - the text messages between the ESP32 and the Raspberry Pi.
//
// One message per line, like GPS receivers use (NMEA):
//
//     $TYPE,field,field,...*CS\n
//
// CS is the XOR of every character between '$' and '*', as two hex digits. A line
// damaged on the way fails the check and is dropped, so a corrupted number can
// never become a motor command. Text (not binary) so it can be read in a serial
// monitor.
//
// Pi -> ESP32
//   V,vx,vy,wz              body velocity (m/s, m/s, rad/s); repeat it at least twice a second
//   G,radius,halfsum,cpr,full,kp,ki,alin,aang,s0,s1,s2,s3   settings (struct RobotConfig)
//   M,wheel,throttle        run one wheel open loop, -1..1 (calibration only)
//   C                       clear latched faults
//   D,0|1                   tuning output (T messages) off / on
//   K                       read the IMU's calibration (answered with K)
//   L,<44 hex digits>       give the IMU a calibration saved earlier
// ESP32 -> Pi
//   H,version               sent at boot and until settings arrive: "send me G"
//   A,type                  acknowledges G, C, D and L
//   E,ms,c0,c1,c2,c3        total encoder counts, 50 Hz. Totals, not differences, so a
//                           lost line loses no distance.
//   S,ms,flags,battery_mv   status, 5 Hz (flags below; battery 0 = not measured)
//   I,ms,gx,gy,gz,ax,ay,az,qw,qx,qy,qz,calib    IMU, 100 Hz, raw integers:
//                           gyro 1/900 rad/s, accel 1/100 m/s^2, quaternion 1/16384,
//                           calib = the BNO055's status byte (2 bits: sys, gyro, accel, mag)
//   K,<44 hex digits>       the IMU's calibration
//   T,ms,ref x4,speed x4,throttle x4    wheel speeds in rad/s, for tuning
//
// No Arduino code in this file, so it is also compiled and tested on a PC.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// status flags (bits of S's second field)
enum StatusFlag : uint32_t {
  FLAG_ESTOP            = 1 << 0,   // emergency stop pressed: motors off
  FLAG_COMMAND_TIMEOUT  = 1 << 1,   // no velocity command lately: motors off
  FLAG_ENCODER_REVERSED = 1 << 2,   // a wheel counts backwards: motors off until C
  FLAG_WHEEL_STALLED    = 1 << 3,   // told to turn but no counts: blocked, or encoder unplugged
  FLAG_NOT_CONFIGURED   = 1 << 4,   // still using config.h's defaults
  FLAG_IMU_MISSING      = 1 << 5,   // the BNO055 doesn't answer
};

inline uint8_t checksum(const char* s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) c ^= (uint8_t)s[i];
  return c;
}

// Checks a received line (without its newline) and cuts it down to "TYPE,field,..."
// in place. Returns nullptr if it isn't a valid message.
inline char* checkLine(char* line) {
  if (line[0] != '$') return nullptr;
  char* star = strrchr(line, '*');
  if (!star || strlen(star) != 3) return nullptr;
  char* end;
  unsigned long got = strtoul(star + 1, &end, 16);
  if (*end != '\0' || got != checksum(line + 1, star - line - 1)) return nullptr;
  *star = '\0';
  return line + 1;
}

// Reads the numbers after the message type. Returns how many there were, or -1 if
// one of them isn't a (finite) number.
inline int parseNumbers(const char* body, float* out, int maxOut) {
  int n = 0;
  const char* p = strchr(body, ',');
  while (p && n < maxOut) {
    char* end;
    float v = strtof(p + 1, &end);
    if (end == p + 1 || (*end != ',' && *end != '\0')) return -1;
    if (!(v > -1e9f && v < 1e9f)) return -1;      // also false for NaN
    out[n++] = v;
    p = (*end == ',') ? end : nullptr;
  }
  return n;
}

// "0A1B..." -> bytes. True if s is exactly n bytes in hex.
inline bool parseHex(const char* s, uint8_t* out, size_t n) {
  if (strlen(s) != 2 * n) return false;
  for (size_t i = 0; i < n; i++) {
    char two[3] = {s[2 * i], s[2 * i + 1], 0};
    char* end;
    out[i] = (uint8_t)strtoul(two, &end, 16);
    if (end != two + 2) return false;
  }
  return true;
}

// Adds "$", the checksum and a newline around body. Returns the length, 0 if too long.
inline size_t frameMessage(const char* body, char* out, size_t outSize) {
  size_t n = strlen(body);
  int w = snprintf(out, outSize, "$%s*%02X\n", body, checksum(body, n));
  return (w > 0 && (size_t)w < outSize) ? (size_t)w : 0;
}
