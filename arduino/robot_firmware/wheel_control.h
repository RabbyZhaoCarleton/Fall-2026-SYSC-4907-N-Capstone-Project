// wheel_control.h - closed-loop speed control of one wheel. Plain C++, tested on a PC.
//
//   throttle = speed / fullSpeed          feedforward: the throttle that should be right
//            + kp * error + ki * sum(error * dt)     PI: corrects what is left
//
// The feedforward does most of the work at once. The PI part makes up for battery
// voltage, load and differences between the motors. There is no D term: encoder
// speeds are too coarse at 50 Hz (about 26 counts per step at 0.3 m/s), and D would
// mostly amplify that noise.
#pragma once
#include <math.h>
#include <stdint.h>

class WheelController {
 public:
  float speed = 0;      // rad/s, measured (lightly filtered)
  float throttle = 0;   // -1..1, last output
  bool reversed = false;   // latched: encoder counts against the drive direction
  bool stalled = false;    // commanded to turn but not turning

  // Forget the past (used whenever the motors are switched off).
  void reset() { integral_ = 0; throttle = 0; reverseSteps_ = stallSteps_ = 0; stalled = false; }

  // Call every control step, also while stopped, to keep the measured speed fresh.
  void measure(int32_t deltaCounts, float countsPerRev, float dt) {
    float raw = deltaCounts * 2.0f * (float)M_PI / countsPerRev / dt;
    speed += 0.5f * (raw - speed);        // smooths the count steps, about 20 ms of lag
  }

  // One control step towards ref (rad/s). Returns the throttle, -1..1.
  float update(float ref, float fullSpeed, float kp, float ki, float dt) {
    if (fabsf(ref) < 0.05f) { reset(); return 0; }     // stopped: don't hum or creep
    watch(ref);
    float error = ref - speed;
    // The correction is limited to +/- TRIM_LIMIT. With a dead encoder the error
    // never goes away, and without a limit the wheel would end up at full speed.
    integral_ = clampf(integral_ + ki * error * dt, -TRIM_LIMIT, TRIM_LIMIT);
    float trim = clampf(kp * error + integral_, -TRIM_LIMIT, TRIM_LIMIT);
    throttle = clampf(ref / fullSpeed + trim, -1, 1);
    return throttle;
  }

 private:
  static constexpr float TRIM_LIMIT = 0.35f;
  float integral_ = 0;
  int reverseSteps_ = 0, stallSteps_ = 0;

  static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

  // Encoder checks. A reversed encoder turns the control loop around: the faster
  // the wheel spins, the more throttle it gets. Catch that within 0.3 s.
  void watch(float ref) {
    bool against = fabsf(ref) > 1.5f && speed * ref < 0 && fabsf(speed) > 1.0f;
    reverseSteps_ = against ? reverseSteps_ + 1 : 0;
    if (reverseSteps_ >= 15) reversed = true;
    bool still = fabsf(ref) > 1.5f && fabsf(speed) < 0.2f;
    stallSteps_ = still ? stallSteps_ + 1 : 0;
    stalled = stallSteps_ >= 25;                       // 0.5 s
  }
};
