// Runs the real robot_firmware.ino on a PC against a simulated chassis.
//
// The firmware's serial port becomes a pseudo-terminal, so the ROS bridge (or any
// serial monitor) connects to it exactly as it would to the ESP32's USB port. The
// chassis model turns the firmware's servo pulses into wheel motion and that motion
// back into encoder edges, which call the firmware's own interrupt routines.
//
//   robot_sim [--link /tmp/esp32] [--reverse-encoder N] [--dead-encoder N] [--blocked N]
//             [--imu 0]        (no IMU connected)
//
// kill -USR1 <pid> toggles the emergency stop; -USR2 makes 10 IMU reads in a row fail.
#include "Arduino.h"
#include "Wire.h"
#include "../config.h"

#include <chrono>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <signal.h>
#include <string>
#include <termios.h>
#include <unistd.h>

void setup();
void loop();

// ---------------------------------------------------------------- simulated chassis
// Every motor is a bit different and none matches config.h, as on a real robot: the
// speed control has to make up for it.
static const double FULL_SPEED[4] = {13.5, 15.5, 14.5, 16.0};   // rad/s at throttle 1.0
static const double MOTOR_LAG = 0.08;                           // s
static const double SIM_CPR = 1100;                             // counts (A edges) per turn
static double wheelSpeed[4], quarterSteps[4];                   // rad/s; position in 1/4 periods
static long lastStep[4];
static int pulseUs[4] = {1500, 1500, 1500, 1500};
static int level[64];
static void (*isrOf[64])();
static int reverseEncoder = -1, deadEncoder = -1, blockedWheel = -1;
static volatile sig_atomic_t estop = 0;

static double throttleOf(int i) {             // what the MDDRC10 makes of the pulse
  int off = pulseUs[i] - 1500;
  if (MOTOR_INVERT[i]) off = -off;
  if (abs(off) <= 35) return 0;
  double t = (abs(off) - 36) / 399.0 / MAX_THROTTLE;
  return off > 0 ? t : -t;
}

static void stepChassis(double dt) {
  for (int i = 0; i < 4; i++) {
    double goal = i == blockedWheel ? 0 : throttleOf(i) * FULL_SPEED[i];
    wheelSpeed[i] += (goal - wheelSpeed[i]) * fmin(1.0, dt / MOTOR_LAG);
    if (i == deadEncoder) continue;
    double dir = i == reverseEncoder ? -1 : 1;
    quarterSteps[i] += dir * wheelSpeed[i] * dt / (2 * M_PI) * SIM_CPR * 2;
    long target = lround(floor(quarterSteps[i]));
    while (lastStep[i] != target) {           // one quarter period at a time
      lastStep[i] += target > lastStep[i] ? 1 : -1;
      int phase = (int)(((lastStep[i] % 4) + 4) % 4);
      static const int A[4] = {0, 0, 1, 1}, B[4] = {0, 1, 1, 0};
      int before = level[ENC_A_PIN[i]];
      level[ENC_A_PIN[i]] = A[phase];
      level[ENC_B_PIN[i]] = B[phase];
      if (before != A[phase] && isrOf[ENC_A_PIN[i]]) isrOf[ENC_A_PIN[i]]();
    }
  }
}

// ---------------------------------------------------------------- simulated IMU
// The body's motion from the wheel speeds, plus noise and gravity.
SimBno055 simImu;
SimWire Wire;
static double bodyV[2], bodyA[2], bodyWz, bodyYaw;

static void stepBody(double dt) {
  if (dt <= 0) return;
  const RobotConfig c;
  const double* w = wheelSpeed;
  double v[2] = {c.wheelRadius / 4 * (w[0] + w[1] + w[2] + w[3]),
                 c.wheelRadius / 4 * (-w[0] + w[1] + w[2] - w[3])};
  bodyWz = c.wheelRadius / (4 * c.halfSum) * (-w[0] + w[1] - w[2] + w[3]);
  for (int i = 0; i < 2; i++) { bodyA[i] = (v[i] - bodyV[i]) / dt; bodyV[i] = v[i]; }
  bodyYaw += bodyWz * dt;
}
static double noise(double sd) {
  double s = 0;
  for (int i = 0; i < 12; i++) s += rand() / (double)RAND_MAX;
  return (s - 6) * sd;
}
void simImuUpdate() {
  bool fusion = simImu.reg[0x3D] == 0x08 && simImu.reg[0x3B] == 0x02;   // mode and units as expected
  simImu.put(0x08, 100 * (bodyA[0] - bodyV[1] * bodyWz + noise(0.03)));
  simImu.put(0x0A, 100 * (bodyA[1] + bodyV[0] * bodyWz + noise(0.03)));
  simImu.put(0x0C, 100 * (9.81 + noise(0.03)));
  for (int i = 0; i < 3; i++) simImu.put(0x14 + 2 * i, 900 * ((i == 2 ? bodyWz : 0) + noise(0.003)));
  simImu.put(0x20, fusion ? 16384 * cos(bodyYaw / 2) : 0);
  simImu.put(0x22, 0);
  simImu.put(0x24, 0);
  simImu.put(0x26, fusion ? 16384 * sin(bodyYaw / 2) : 0);
  simImu.reg[0x35] = 0x3C;                             // gyro 3, accel 3
}

// ---------------------------------------------------------------- Arduino functions
static const auto t0 = std::chrono::steady_clock::now();
static double seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}
uint32_t millis() { return (uint32_t)(seconds() * 1000); }
void pinMode(int, int) {}
int digitalRead(int pin) { return pin == ESTOP_PIN ? (estop ? LOW : HIGH) : level[pin]; }
void attachInterrupt(int pin, void (*isr)(), int) { isrOf[pin] = isr; }
bool ledcAttach(int, uint32_t, uint8_t) { return true; }
bool ledcWrite(int pin, uint32_t duty) {
  for (int i = 0; i < 4; i++)
    if (MOTOR_PIN[i] == pin) pulseUs[i] = (int)lround(duty * 20000.0 / 65535.0);
  return true;
}
uint32_t analogReadMilliVolts(int) { return (uint32_t)(11800 / BATTERY_DIVIDER); }

static int pty_fd = -1;
SimSerial Serial;
int SimSerial::available() { pollfd p{pty_fd, POLLIN, 0}; return poll(&p, 1, 0) > 0 && (p.revents & POLLIN); }
int SimSerial::read() { uint8_t c; return ::read(pty_fd, &c, 1) == 1 ? c : -1; }
int SimSerial::availableForWrite() { pollfd p{pty_fd, POLLOUT, 0}; return poll(&p, 1, 0) > 0 && (p.revents & POLLOUT) ? 1024 : 0; }
size_t SimSerial::write(const uint8_t* d, size_t n) { ssize_t w = ::write(pty_fd, d, n); return w > 0 ? w : 0; }

static std::string linkPath = "/tmp/esp32";
static void quit(int) { unlink(linkPath.c_str()); _exit(0); }

int main(int argc, char** argv) {
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string a = argv[i];
    if (a == "--link") linkPath = argv[i + 1];
    else if (a == "--reverse-encoder") reverseEncoder = atoi(argv[i + 1]);
    else if (a == "--dead-encoder") deadEncoder = atoi(argv[i + 1]);
    else if (a == "--imu") simImu.present = atoi(argv[i + 1]) != 0;
    else if (a == "--blocked") blockedWheel = atoi(argv[i + 1]);
    else { fprintf(stderr, "unknown option %s\n", a.c_str()); return 2; }
  }
  int slave;                                   // kept open so the port survives a disconnect
  char name[128];
  termios tio{};
  cfmakeraw(&tio);
  if (openpty(&pty_fd, &slave, name, &tio, nullptr) != 0) { perror("openpty"); return 1; }
  fcntl(pty_fd, F_SETFL, O_NONBLOCK);
  unlink(linkPath.c_str());
  if (symlink(name, linkPath.c_str()) != 0) { perror("symlink"); return 1; }
  signal(SIGINT, quit); signal(SIGTERM, quit);
  signal(SIGUSR1, [](int) { estop = !estop; });
  signal(SIGUSR2, [](int) { simImu.ignoreReads = 10; });
  printf("Simulated ESP32 on %s\n", linkPath.c_str()); fflush(stdout);

  setup();
  double last = seconds();
  while (true) {
    double now = seconds();
    stepChassis(now - last);
    stepBody(now - last);
    last = now;
    loop();
    usleep(500);
  }
}
