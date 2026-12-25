# Motor firmware and ESP32 bridge: how it works

This guide covers how a velocity command from Nav2 becomes wheel motion, and how the wheel motion comes back as odometry. There are two parts:

* **`arduino/robot_firmware`** runs on the ESP32. It holds each wheel at the right speed.
* **`esp32_bridge`** is the ROS 2 node on the Raspberry Pi. It connects ROS topics to the ESP32 over USB.

It replaces the first version on the `MotorESP32Move` branch, which was written for a PWM + direction driver. The team's MDDRC10 boards take servo pulses instead.

## 1. The big picture

```mermaid
flowchart LR
    NAV[Nav2] -->|cmd_vel_monitored| REC[collision_recovery] -->|/cmd_vel TwistStamped| BR
    subgraph Pi [Raspberry Pi 5]
        NAV
        REC
        BR[esp32_bridge]
        EKF[EKF robot_localization]
    end
    BR -->|"$V vx,vy,wz"| FW
    FW -->|"$E encoder counts, 50 Hz"| BR
    subgraph ESP32
        FW[robot_firmware]
    end
    FW -->|servo pulses| DRV[2x MDDRC10] --> M[4 motors]
    M -->|encoder edges| FW
    BR -->|/odom| EKF -->|TF odom to base_footprint| SLAM[SLAM + Nav2]
    BR -->|/joint_states| GUI[GUI, robot model]
```

| Topic / service | Type | Direction | Connected to |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | in | `collision_recovery` (from Nav2) |
| `/odom` | `nav_msgs/Odometry` | out, 50 Hz | EKF in `maze_navigation` |
| `/imu` | `sensor_msgs/Imu` | out, 100 Hz | EKF, `collision_recovery`, GUI; see `sensor_bringup/docs/imu-guide.md` |
| `/joint_states` | `sensor_msgs/JointState` | out, 50 Hz | `robot_state_publisher`, GUI wheel tab |
| `/battery_state` | `sensor_msgs/BatteryState` | out, 5 Hz | GUI (once the divider is wired) |
| `/estop` | `std_msgs/Bool`, latched | out | anything that must know about the switch |
| `/esp32_bridge/status` | `std_msgs/String`, latched | out | `OK` or the active faults |
| `/esp32_bridge/clear_faults` | `std_srvs/Trigger` | service | you, after fixing a reversed encoder |

## 2. What the firmware does, 50 times a second

1. **Measure.** Interrupts count every edge of encoder channel A. The difference since the last step gives each wheel's speed.
2. **Check for reasons to stop:** e-stop pressed, no command for 0.5 s, or an encoder that counts backwards.
3. **Ramp.** The commanded body velocity is approached at 1 m/s². `maze_recovery`'s collision check assumes exactly this ramp, so change both together.
4. **Split over the wheels** (`mecanum.h`). For wheel radius *r* and *h* = (wheelbase + track) / 2:

       front left  = (vx − vy − h·wz) / r      front right = (vx + vy + h·wz) / r
       rear left   = (vx + vy − h·wz) / r      rear right  = (vx − vy + h·wz) / r

   If one wheel would be too fast, all four slow down by the same factor, so the robot stays on its path.
5. **Control each wheel** (`wheel_control.h`): `throttle = speed / full_speed + PI correction`. The first term is a good guess; the PI part removes the rest of the error.
6. **Send a servo pulse:** 1500 µs = stop, more = forward, less = backward, skipping the driver's dead band. Throttle is capped at 70 % because the motors are rated 9 V and a full battery is 12.6 V.

### Why a PI controller and not PID?

At 0.3 m/s a wheel gives about 26 counts per step, so the measured speed moves in steps of about 4 %. A D term reacts to exactly those steps and would add noise, not stability.

## 3. The messages

Plain text with a checksum, for example `$V,0.3000,0.0000,0.0000*67`. The full list is at the top of `protocol.h`. Three decisions matter:

* **A damaged line is dropped.** A flipped digit can never become a motor command.
* **Encoder counts are totals, not differences.** If a line is lost, the next one still has the full distance.
* **The Pi sends the settings.** The ESP32 says `$H` until it has them. Changing a gain means editing a YAML file, not uploading firmware.

## 4. Setting it up on the robot

### Upload the firmware
Arduino IDE → open `arduino/robot_firmware/robot_firmware.ino` → board "ESP32 Dev Module" → upload. **Power order: USB first, then the battery.** The drivers must see a stop pulse when they power up.

### The serial port
The bridge opens `/dev/esp32`. The ESP32 and the LiDAR can use the *same* kind of USB chip (CP2102), so a rule on the chip type alone can mix them up. Unplug the LiDAR, plug in the ESP32, and find its own name:

```bash
ls -l /dev/serial/by-id/
```

Then set `port:` in `config/esp32_bridge.yaml` to that full path. If both boards show the same name, use `/dev/serial/by-path/` and always use the same USB sockets.

### Measure these before trusting the odometry
| Value | How |
|---|---|
| `wheelbase`, `track` | Ruler, wheel centre to wheel centre. Correct them in `mecanum_robot.urdf.xacro` too. |
| `counts_per_rev` | `ros2 run esp32_bridge wheel_check --cpr` and turn a wheel 5 times by hand |
| `encoder_signs`, `full_speed` | **Robot on blocks.** `ros2 run esp32_bridge wheel_check --counts-per-rev <value>` |

Stop the bridge before `wheel_check`: only one program can use the port. Its output can be pasted into `config/esp32_bridge.yaml`.

### Run it
```bash
ros2 launch esp32_bridge bridge.launch.py              # with the EKF; needs /imu
ros2 launch esp32_bridge bridge.launch.py ekf:=false   # wheels only, without an IMU
```

First test, still on blocks:
```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

## 5. Trying it without a robot

`arduino/robot_firmware/host_sim` runs the **real firmware code** on a PC with a simulated chassis:

```bash
arduino/robot_firmware/host_sim/build.sh && /tmp/robot_sim
ros2 launch esp32_bridge bridge.launch.py port:=/tmp/esp32 ekf:=false
```

Tests: `cd esp32_bridge && python3 -m pytest -q test`

## 6. When something is wrong

| Status | Meaning | What to do |
|---|---|---|
| `DISCONNECTED` | The port can't be opened | Check the cable and `port:`. Permission error: `sudo usermod -aG dialout $USER`, then log in again. |
| `NO DATA` | Port open, nothing arrives | Wrong port (the LiDAR?) or no firmware |
| `ENCODER_REVERSED` | A wheel counts against its drive direction; motors are off | Run `wheel_check`, fix `encoder_signs`, restart the bridge |
| `WHEEL_STALLED` | Told to turn but no counts | Something blocks the wheel, or its encoder is unplugged |
| `IMU_MISSING` | The BNO055 doesn't answer | Normal for a second after start-up. Otherwise see the IMU guide. |
| `ESTOP` | Switch pressed | Release it. The robot waits for a new command. |

## 7. What has and hasn't been tested

* **Tested:** the firmware compiles and links for the ESP32 (arduino-esp32 3.0.7). The same code runs against the simulated chassis, driven by the real ROS node.
* **Not tested: the real robot.** `full_speed`, `counts_per_rev`, the encoder directions and the PI gains are guesses until `wheel_check` has been run.
* **Not wired yet:** the e-stop (GPIO 23) and the battery divider (GPIO 4) use the pins suggested in `lidar_bringup/pinout.py`. Battery reading is off until `BATTERY_ENABLED` is set in `config.h`. **The software e-stop doesn't replace a switch that cuts motor power.**

## 8. Questions you may be asked

* **Why does the ESP32 control the wheels and not the Pi?** The Pi runs Linux, which can pause any program for some milliseconds. A wheel controller needs an even beat, and it must still stop the robot when the Pi crashes.
* **Why doesn't the bridge publish `odom → base_footprint`?** The EKF does, using the IMU's turn rate, because mecanum wheels slip when turning. Two publishers of one transform would make the robot jump.
* **What happens if the Wi-Fi or the Pi fails?** No commands arrive, so the ESP32 stops the wheels after 0.5 s.
* **How is a reversed encoder dangerous?** The controller would see "too slow" and add throttle, making it worse, up to full speed. The firmware notices the opposite sign within 0.3 s and switches off.
