# Fall-2026-SYSC-4806-N-Capstone-Project

An autonomous robot that maps an unknown grid maze with a 2D lidar (SLAM), plans how to deliver objects to the right exits, and does it with a 6-DOF arm. ROS 2 Jazzy packages for the Gazebo simulation and the real robot (Raspberry Pi 5).

| Package | Purpose |
|---|---|
| `maze_description` | Robot model (URDF/xacro) |
| `maze_navigation` | SLAM (slam_toolbox or Hector), Nav2 and explore_lite configuration |
| `maze_bringup` | Hardware drivers and launch files for the real robot |
| `maze_recovery` | Collision recovery: detects a collision, backs up and plans around the spot |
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
| `recovery` | `true` | With Nav2: run collision recovery (see below) |
| `ekf` | `true` | Fuse wheel odometry with the IMU gyro in an EKF; `false` uses wheel odometry alone |
| `world` | `maze_sim/worlds/maze.sdf` | World file to load (see below) |
| `x_pose`, `y_pose` | `0.25`, `-0.25` | Robot start position (m) |
| `real_time_factor` | `1.0` | Run the simulation up to this many times faster than real time (0.1-10). A ceiling only: a busy machine runs slower, so check the real-time factor the monitor shows. `gui:=false rviz:=false` leave more CPU for it |
| `clock_rate` | `250` | Publish `/clock` at most this many times per simulated second (100-1000; `0` = every 1 ms physics step, as Gazebo does). Every node on simulation time handles each tick |

`map_resolution:=0.03` sets the grid cell size, in metres, of SLAM's map (Hector or slam_toolbox) and of both Nav2 costmaps, overriding their parameter files; Hector's map keeps the area set in `hector_maze.yaml`. explore_lite and collision_recovery take the cell size from the map.

`--show-args` lists every argument, including the parameter-file overrides: `slam_params` (slam_toolbox), `hector_params` (Hector), `nav_params`, `explore_params` and `ekf_params`, each defaulting to the matching file in `maze_navigation/config/`, and `recovery_params` (`maze_recovery/config/recovery.yaml`).

**SLAM backends.** `slam_toolbox` (the default) uses odometry as the starting guess for scan matching and closes loops. `hector` (`hector_mapping`, configured in `maze_navigation/config/hector_maze.yaml`) matches each scan against the map built so far, with no odometry and no loop closure. That makes it a useful check that mapping doesn't depend on the wheels, but it can lose track on fast turns. Both publish `/map` and `map -> odom`, so Nav2 and explore_lite work the same with either.

**Worlds** are in `maze_sim/worlds/`: `maze.sdf` (the default small maze), `two_exits_3m.sdf` (3 m square, 2 exits), `maze_big.sdf` (3 m square, 3 exits) and `maze_big_low_wall.sdf` (the same maze with a wall too low for the lidar, for testing collision recovery). `loop_closure_twins_5m.sdf` (5 m square, 3 exits) has three walled 4 x 4-cell blocks with identical walls inside, to show slam_toolbox closing a loop in the wrong block; run it with `slam_params:=$(ros2 pkg prefix maze_navigation)/share/maze_navigation/config/slam_maze_false_loop_demo.yaml`, which restores the loop-closure search window from before commit e769d32 (demo only). Its layout and a picture are in `maze_sim/layouts/`. For example, to explore the big maze with Hector and no RViz:

```bash
ros2 launch maze_sim maze.launch.py world:=$(ros2 pkg prefix maze_sim)/share/maze_sim/worlds/maze_big.sdf \
  slam_backend:=hector explore:=true rviz:=false
```

**Collision recovery** (`maze_recovery`, on by default whenever Nav2 runs). The lidar can't see a wall lower than its scan plane, so the robot can drive into one. The `collision_recovery` node sits between Nav2 and the motors and:

1. **Detects the collision.** It compares the IMU's acceleration with the acceleration the current movement command should produce, and calls it a collision when deceleration along the direction of travel exceeds a threshold that grows with speed and turn rate. Slow bumps barely register on the IMU, so it also calls it a collision when the command keeps asking for motion but the lidar ranges don't change. It also steps in when the robot is **stuck**: Nav2 has failed two goals in a row for a reason on the robot's side, such as being too close to a wall to plan. Failures about the goal (no path to that frontier, goal occupied or off the map) don't count, nor does a goal replaced by a newer one; a goal that succeeds resets the count. If it gets stuck three times at the same spot, it stops trying there and logs an error instead of looping. And it steps in when the robot has **left the maze**: once explore_lite has found a maze exit, being on unmapped ground for 1.5 s means the robot crossed one. Then it drives back along its path history only until it is on mapped ground again, centres in that cell and resumes.
2. **Stops.** It blocks every Nav2 command, pauses explore_lite, cancels Nav2's goals (including any sent while it recovers), and logs the event to `~/maze_runs/collisions.csv` and the terminal.
3. **Backs up** along the robot's recorded path history until it is equally far from two opposite walls (or at a cell centre), never bringing its centre within 0.20 m of a wall behind it. It then moves to the centre of the cell it's in, sliding sideways if needed (the robot is mecanum). The centre is 0.25 m from every wall, so Nav2 can plan from there.
4. **Avoids the spot.** It adds a virtual wall along the cell edge it hit, which Nav2's costmaps treat like a real wall, so the next path goes through other cells. Then it clears Nav2's costmaps of stale marks and resumes exploring. If the lidar can see what was hit (a scrape against a known wall), or the robot was stuck rather than hit something, it backs up but adds no wall.

To try it:

```bash
ros2 launch maze_sim maze.launch.py world:=$(ros2 pkg prefix maze_sim)/share/maze_sim/worlds/maze_big_low_wall.sdf explore:=true
```

Nav2's own recovery behaviours (costmap clearing, spin, wait, back up) are switched off in its behaviour trees (`maze_navigation/config/behavior_trees/`), so a failed plan or path fails the goal at once and `collision_recovery` is the only thing that recovers. Thresholds and distances are in `maze_recovery/config/recovery.yaml`. To tune detection, watch `ros2 topic echo /collision_recovery/imu_check` (x: unexplained deceleration, y: threshold, z: speed). In RViz, add `/collision_recovery/markers` (virtual walls and hits) and `/collision_recovery/path_history`. The virtual walls assume the maze grid starts at the world origin with 0.5 m cells, the same as `make_maze.py`.

Useful commands while it runs (from a second terminal):

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maze_map                       # save the map
ros2 topic pub --once /explore/resume std_msgs/msg/Bool "{data: false}"     # pause exploring (true resumes)
```

**Change the maze:** edit the ASCII drawing in `maze_sim/scripts/make_maze.py` and run it; it writes `maze_sim/worlds/maze.sdf`.

**The robot** is the four-wheel mecanum chassis we use (Swaytail/SZDoit MC200), modelled in `maze_description/urdf/mecanum_robot.urdf.xacro`: a 200 × 150 × 3 mm top plate 80 mm above the floor, 80 mm mecanum wheels under its long sides (about 200 × 230 mm overall), IMU at the centre of the body, RPLIDAR C1 30 mm behind it on the plate. Wheelbase (110 mm) and track (193 mm) are estimates from the product photo; measure the real robot and correct the values at the top of the xacro. `cmd_vel` takes `linear.y` for sideways driving (Nav2 does not use it yet). The simulated lidar keeps the TurtleBot3 LDS settings (5 Hz, 360 points, 3.5 m) that the SLAM and Nav2 configs are tuned for.

**Common problems:** "A Gazebo server is already running" or the robot stutters → run `gzkill`. Gazebo/RViz slow → `python3 tools/check_gpu.py`; if it says `llvmpipe`, rerun `./setup.sh`. Gazebo window crashes → use `gui:=false`. RViz ignores clicks → minimize and restore it, or `wsl --shutdown` from PowerShell.
