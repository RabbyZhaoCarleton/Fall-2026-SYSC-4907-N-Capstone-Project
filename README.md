# Fall-2026-SYSC-4806-N-Capstone-Project

An autonomous robot that maps an unknown grid maze with a 2D lidar (SLAM), plans how to deliver objects to the right exits, and does it with a 6-DOF arm. ROS 2 Jazzy packages for the Gazebo simulation and the real robot (Raspberry Pi 5).

| Package | Purpose |
|---|---|
| `maze_description` | Robot model (URDF/xacro) |
| `maze_navigation` | SLAM (slam_toolbox or Hector), Nav2 and explore_lite configuration |
| `maze_bringup` | Hardware drivers and launch files for the real robot |
| `maze_sim` | Gazebo worlds, maze generator, simulation launch files |

## Setup

Windows users work inside WSL with Ubuntu 24.04. In **PowerShell as administrator**:

```powershell
wsl --install -d Ubuntu-24.04
```

Then, in the **Ubuntu** terminal, sign in to GitHub (the repository is private):

```bash
sudo apt update && sudo apt install -y gh git
gh config set browser "/mnt/c/Windows/System32/rundll32.exe url.dll,FileProtocolHandler"
gh auth login        # GitHub.com, HTTPS, authenticate Git: yes, web browser
gh auth setup-git
```

Clone to exactly this location (inside Linux, not under `/mnt/c`) and run the setup script:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
gh repo clone RabbyZhaoCarleton/Fall-2026-SYSC-4806-N-Capstone-Project capstone
cd capstone && ./setup.sh
```

`setup.sh` installs ROS 2 Jazzy and all dependencies, fetches the pinned third-party packages, builds the workspace and updates `~/.bashrc`. Open a **new** terminal afterwards. On the Raspberry Pi use `./setup.sh --robot` (skips Gazebo and simulation packages).

Edit the code with VS Code's **WSL** extension: `code ~/ros2_ws/src/capstone`.

## Updating, switching branches and running

```bash
cd ~/ros2_ws/src/capstone
git pull                    # or: git switch <branch> && git pull
./setup.sh                  # safe to rerun; picks up new dependencies and rebuilds
```

If only code in existing packages changed, rebuilding is enough:

```bash
cd ~/ros2_ws && colcon build --symlink-install
```

Always build from `~/ros2_ws`, never from inside `src`, and open a new terminal after a package is added. If switching branches leaves errors like `package '...' not found`, do a clean build: `cd ~/ros2_ws && rm -rf build install log && colcon build --symlink-install`.

Then run the simulation:

```bash
ros2 launch maze_sim maze.launch.py explore:=true gui:=false
```

Work on a branch and open a pull request rather than pushing to `main`; the **build** check must pass before merging.

## Using the simulation

```bash
ros2 launch maze_sim maze.launch.py [argument:=value ...]
```

| Argument | Default | Meaning |
|---|---|---|
| `explore` | `false` | Start Nav2 and explore_lite to map the maze autonomously |
| `nav` | `false` | Start Nav2 only; send goals with **2D Goal Pose** in RViz |
| `shutdown_when_done` | `false` | Stop everything (Gazebo, SLAM, Nav2, the recording) once exploring ends. Off: the rest keeps running so you can look at the map |
| `gui` | `true` | Open the Gazebo window (the simulation runs either way) |
| `rviz` | `true` | Open RViz |
| `monitor` | `true` | Open the maze monitor (live view, run recording and replay) |
| `monitor_record` | `true` | Save the run to `~/maze_runs` (only with `monitor:=true`) |
| `slam` | `true` | Start SLAM, using the backend chosen by `slam_backend` |
| `slam_backend` | `slam_toolbox` | `slam_toolbox` or `hector` (see below) |
| `ekf` | `true` | Fuse wheel odometry with the IMU gyro in an EKF; `false` uses wheel odometry alone |
| `world` | `maze_sim/worlds/maze.sdf` | World file to load (see below) |
| `x_pose`, `y_pose` | `0.25`, `-0.25` | Robot start position (m) |

`--show-args` lists every argument, including the parameter-file overrides: `slam_params` (slam_toolbox), `hector_params` (Hector), `nav_params`, `explore_params` and `ekf_params`. Each defaults to the matching file in `maze_navigation/config/`.

**SLAM backends.** `slam_toolbox` (the default) uses odometry as the starting guess for scan matching and closes loops. `hector` (`hector_mapping`, configured in `maze_navigation/config/hector_maze.yaml`) matches each scan against the map built so far, with no odometry and no loop closure. That makes it a useful check that mapping doesn't depend on the wheels, but it can lose track on fast turns. Both publish `/map` and `map -> odom`, so Nav2 and explore_lite work the same with either.

**Worlds** are in `maze_sim/worlds/`: `maze.sdf` (the default small maze), `two_exits_3m.sdf` (3 m square, 2 exits) and `maze_big.sdf` (3 m square, 3 exits). For example, to explore the big maze with Hector and no RViz:

```bash
ros2 launch maze_sim maze.launch.py world:=$(ros2 pkg prefix maze_sim)/share/maze_sim/worlds/maze_big.sdf \
  slam_backend:=hector explore:=true rviz:=false
```

Useful commands while it runs (from a second terminal):

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maze_map                       # save the map
ros2 topic pub --once /explore/resume std_msgs/msg/Bool "{data: false}"     # pause exploring (true resumes)
```

**Change the maze:** edit the ASCII drawing in `maze_sim/scripts/make_maze.py` and run it; it writes `maze_sim/worlds/maze.sdf`.

**The robot** is the four-wheel mecanum chassis we use (Swaytail/SZDoit MC200), modelled in `maze_description/urdf/mecanum_robot.urdf.xacro`: a 200 × 150 × 3 mm top plate 80 mm above the floor, 80 mm mecanum wheels under its long sides (about 200 × 230 mm overall), IMU at the centre of the body, RPLIDAR C1 30 mm behind it on the plate. Wheelbase (110 mm) and track (193 mm) are estimates from the product photo; measure the real robot and correct the values at the top of the xacro. `cmd_vel` takes `linear.y` for sideways driving (Nav2 does not use it yet). The simulated lidar keeps the TurtleBot3 LDS settings (5 Hz, 360 points, 3.5 m) that the SLAM and Nav2 configs are tuned for.

**Common problems:** "A Gazebo server is already running" or the robot stutters → run `gzkill`. Gazebo/RViz slow → `python3 tools/check_gpu.py`; if it says `llvmpipe`, rerun `./setup.sh`. Gazebo window crashes → use `gui:=false`. RViz ignores clicks → minimize and restore it, or `wsl --shutdown` from PowerShell.
