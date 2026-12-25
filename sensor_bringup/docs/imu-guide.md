# IMU (BNO055): how it works

## 1. From the chip to the rest of the robot

```mermaid
flowchart LR
    IMU[GY-BNO055] -->|I2C, pins 21 / 22| ESP["ESP32: imu_bno055.h"]
    ESP -->|"$I over USB, 100 Hz"| BR[esp32_bridge]
    BR -->|/imu sensor_msgs/Imu| EKF[EKF: turn rate]
    BR -->|/imu| REC[collision_recovery: deceleration]
    BR -->|/imu| GUI[GUI: IMU tab]
```

| Topic / service | Type | What |
|---|---|---|
| `/imu` | `sensor_msgs/Imu`, 100 Hz | orientation, turn rate (rad/s), acceleration (m/s², gravity included) in `imu_link` |
| `/esp32_bridge/imu_calibration` | `std_msgs/String`, latched | `gyro 3 accel 3` = fully calibrated |
| `/esp32_bridge/save_imu_calibration` | `std_srvs/Trigger` | stores the calibration on the Pi |

There is no separate IMU node: the IMU hangs on the ESP32, which already has one serial link to the Pi, and only one program can use that link. The driver is `arduino/robot_firmware/imu_bno055.h` plus `on_imu()` in `esp32_bridge`. This package, `sensor_bringup`, has the calibration and test tools.

**Who uses it**

* **EKF** (`maze_navigation/config/ekf_maze.yaml`): only the turn rate. Mecanum wheels slip when turning, and the gyro doesn't.
* **`collision_recovery`**: compares the measured deceleration with what the command should cause. A sudden extra deceleration is a collision.

## 2. Design decisions

* **Magnetometer off** (the chip's IMUPLUS mode). Motors and the metal in the Maker Lab would bend the heading. It therefore starts at 0 and drifts slowly, which is fine: SLAM corrects the heading, and the EKF uses only the turn rate.
* **No Arduino library.** The usual ones wait up to a second while the chip starts, which would freeze the wheel control. This driver does one small step at a time.
* **Time stamps** come from the ESP32's clock, converted to the Pi's (`ClockSync`). USB delivers messages in batches, so arrival times alone would jitter.

### The clock-stretching concern

The BNO055 sometimes holds the I2C clock while it is busy, and the ESP32 tolerates that only up to a limit. The driver reads everything in one block, limits how long a bus error can take, throws away samples whose quaternion doesn't have length 1, and resets the chip after 10 failures in a row. The status then shows `IMU_MISSING` and recovers by itself.

If it keeps coming back on the real board: shorten the wires, check the pull-ups, then move the IMU to the Pi's I2C. `/imu` stays the same topic, so nothing else changes.

## 3. Wiring

| BNO055 | ESP32 |
|---|---|
| VIN | 3V3 |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

The pins are suggestions from `pinout.py`; change them in `config.h`. Mount the board flat with x forward and z up. If it's mounted another way, turn `imu_joint` in `maze_description` instead of changing code.

## 4. Calibrate, then test

```bash
ros2 launch esp32_bridge bridge.launch.py
ros2 run sensor_bringup imu_calibrate            # once; follow the instructions
ros2 run sensor_bringup imu_test --still         # noise, drift, values for the YAML file
ros2 run sensor_bringup imu_test --turn 90       # then 180 and 360
ros2 run sensor_bringup imu_test --gravity       # 6 positions
```

`imu_test` covers proposal test 4.1.4 and adds every result to `~/sensor_logs/imu_test.csv` for the report. A 3° error is allowed for turns (`--tolerance`); the proposal gives no number, so agree on one.

## 5. Without the hardware

The simulated ESP32 has a simulated BNO055, so everything above also runs on a PC (see `esp32_bridge/docs/motor-guide.md`, section 5). `--imu 0` leaves it out; `pkill -USR2 robot_sim` causes bus errors.

## 6. What has and hasn't been tested

* **Tested:** compiles for the ESP32; start-up, 100 Hz output, turn rate, gravity, saving and restoring the calibration, a missing IMU, and recovery from bus errors, all against the simulated chip.
* **Not tested: the real chip.** Clock stretching in particular only shows up on real hardware.

## 7. Questions you may be asked

* **Why is z about 9.81 when nothing moves?** An accelerometer feels the push of the table, which cancels gravity. ROS expects it that way (REP 145).
* **Why not use the IMU for distance?** Distance needs acceleration added up twice, and tiny errors grow with the square of time. The wheels measure distance far better.
* **What if the IMU fails during a run?** The wheels keep working, but the EKF gets no turn rate and collision detection loses its IMU check. The status topic shows `IMU_MISSING`.
