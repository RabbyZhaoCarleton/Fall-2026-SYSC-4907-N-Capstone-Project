# Arduino

Microcontroller firmware (Arduino / ESP32 sketches) for the robot.

| Sketch | What it is |
|---|---|
| `robot_firmware/` | **The robot's firmware**: closed-loop wheel control, encoders, e-stop. Used with the ROS 2 package `esp32_bridge`; see `esp32_bridge/docs/motor-guide.md`. |
| `drive_test.ino`, `turn_test.ino`, `mddrc10_test.ino` | Stand-alone bench tests, controlled from the serial monitor |

Put each sketch in its own folder named after its `.ino` file, e.g.
`arduino/motor_control/motor_control.ino`, as the Arduino IDE expects.
