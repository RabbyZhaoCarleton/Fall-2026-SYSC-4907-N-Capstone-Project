// mecanum.h - body velocity <-> wheel speeds. Plain C++, tested on a PC.
//
// x forward, y left, turning counter-clockwise positive (ROS REP 103). Seen from
// above, the rollers form an X. halfSum = lx + ly, where lx and ly are half the
// wheelbase and half the track.
#pragma once
#include <math.h>

// Wheel speeds (rad/s) for a body velocity, wheel order FL, FR, RL, RR.
inline void bodyToWheels(float vx, float vy, float wz, float radius, float halfSum, float w[4]) {
  float turn = halfSum * wz;
  w[0] = (vx - vy - turn) / radius;
  w[1] = (vx + vy + turn) / radius;
  w[2] = (vx + vy - turn) / radius;
  w[3] = (vx - vy + turn) / radius;
}

// If a wheel would have to turn faster than it can, slow all four by the same
// factor: the robot then drives the same path, only slower. Limiting just the one
// wheel would bend the path.
inline void limitWheels(float w[4], float maxSpeed) {
  float top = 0;
  for (int i = 0; i < 4; i++) top = fmaxf(top, fabsf(w[i]));
  if (top > maxSpeed && top > 0)
    for (int i = 0; i < 4; i++) w[i] *= maxSpeed / top;
}

// Moves value towards target by at most step.
inline float rampTowards(float value, float target, float step) {
  float d = target - value;
  if (d > step) d = step;
  if (d < -step) d = -step;
  return value + d;
}
