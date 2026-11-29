# maze_bringup

Launch files for the real robot. For now: live mapping with the **RPLIDAR C1** and **Hector SLAM**, shown in RViz.

Hector SLAM tracks the lidar by scan matching alone (no wheel odometry), so you can map by carrying the lidar around by hand.

## 1. Install (once)

```bash
cd ~/ros2_ws/src/capstone
git switch feature/hector-slam && git pull
./setup.sh
```

`setup.sh` fetches the lidar driver (`sllidar_ros2`) and Hector SLAM (`hector_slam`, a community ROS 2 port, since the official one is ROS 1 only) into `~/ros2_ws/src` and builds them with this package. Open a new terminal afterwards.

## 2. Connect the lidar

**WSL (Windows laptop):** WSL cannot see USB devices until Windows hands them over.

1. Once per machine, install usbipd-win in **PowerShell as administrator**: `winget install usbipd`.
2. Plug in the lidar and find it: `usbipd list`. It is the line **Silicon Labs CP210x USB to UART Bridge**. Note its `BUSID` (for example `2-4`).
3. Once per device, as **administrator**: `usbipd bind --busid <BUSID>`.
4. Every time you replug the lidar or restart WSL, in normal PowerShell: `usbipd attach --wsl --busid <BUSID>`.

**Raspberry Pi / native Ubuntu:** just plug it in. If you get a permission error: `sudo usermod -aG dialout $USER`, then log out and back in.

Check that it showed up in Ubuntu:

```bash
ls /dev/ttyUSB*        # should print /dev/ttyUSB0
```

## 3. Map

```bash
ros2 launch maze_bringup hector_slam.launch.py
```

RViz opens with a top-down view: the map (grey/black), the live scan (red dots), and the estimated lidar pose (green arrow). Move and turn the lidar **slowly**. Fast spins make Hector lose track and smear the map.

Save the map from a second terminal while it runs:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maze_map
```

Restart the launch to clear the map.

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `serial_port` | `/dev/ttyUSB0` | Lidar serial port |
| `use_rviz` | `true` | Open RViz (set `false` on the Pi) |
| `scan_mode` | `Standard` | C1 scan mode; `""` lets the driver choose |
| `lidar_x`, `lidar_y`, `lidar_z`, `lidar_yaw` | `0`, `0`, `0.10`, `0` | Lidar position on the robot (m, rad), relative to `base_link` |
| `params_file` | `config/hector_mapping.yaml` | Hector parameters (map size, resolution, range limits) |

## Common problems

| Symptom | Fix |
|---|---|
| `Lidar serial port '/dev/ttyUSB0' is missing` | WSL: run `usbipd attach --wsl --busid <BUSID>` again. Elsewhere: check the cable, `dmesg \| tail`. |
| `usbipd attach` fails with `WSL failed to parse distributions` | Run it from a PowerShell window, not from inside WSL. |
| `SL_RESULT_OPERATION_TIMEOUT` | Wrong baud rate or another program has the port open. The C1 needs 460800 (set in the launch file). |
| RViz shows the scan but no map | Wait a second (the map is published once per second), and check the Fixed Frame is `map`. |
| Map smears or doubles up | Moved or turned too fast. Restart the launch and go slower. |
| `package 'hector_mapping' not found` | Rerun `./setup.sh`, then open a new terminal. |
