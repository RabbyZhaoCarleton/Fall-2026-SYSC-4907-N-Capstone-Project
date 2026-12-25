# Simulated ESP32

Runs the real `robot_firmware.ino` on a PC, wired to a simulated chassis (four slightly different motors, encoders, e-stop). Its serial port appears as `/tmp/esp32`, so the ROS bridge can't tell it from the robot.

```bash
arduino/robot_firmware/host_sim/build.sh        # needs g++
/tmp/robot_sim                                  # leave running
ros2 launch esp32_bridge bridge.launch.py port:=/tmp/esp32
```

Faults to try: `--reverse-encoder 2`, `--dead-encoder 1`, `--blocked 0` (wheel numbers: 0 FL, 1 FR, 2 RL, 3 RR). `pkill -USR1 robot_sim` presses or releases the emergency stop.
