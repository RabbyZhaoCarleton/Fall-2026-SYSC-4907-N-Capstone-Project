# Ground control station GUI: how it works

This guide covers `maze_gcs`, the operator GUI for the maze robot. It explains
what the GUI shows, how it connects to ROS 2, which topics and messages it
uses, how the start/stop/e-stop/manual-drive controls reach the motors, and how
to run and test it.

Requirements covered: **FR-10** (map with the robot's position and planned
path, camera feed with detection overlay, system status: battery, task
progress, faults), **FR-11** (start, stop and override the robot), **FR-12**
(software e-stop), **NFR-7** (latency check, ≤ 500 ms) and **NFR-8** (the
robot stops within 10 s if the link is lost).

## 1. What it is

A web page (HTML + JavaScript, no build step) that talks to ROS 2 through
**rosbridge**. rosbridge is the standard ROS package that turns topics and
services into JSON over a WebSocket. Any browser on the network can open the
GUI: the GCS laptop, a second laptop, or a tablet.

```mermaid
flowchart LR
    subgraph Robot [Raspberry Pi 5 + ESP32]
        SLAM[slam_toolbox] -->|/map, TF| BUS((ROS 2))
        LIDAR[RPLIDAR C1] -->|/scan| BUS
        IMU[BNO055] -->|/imu| BUS
        ESP[ESP32 bridge] -->|/odom, /joint_states| BUS
        EXP[explore_lite] -->|/explore/*| BUS
        TM[task_manager + global_planner] -->|/delivery/*| BUS
        MUX[twist_mux] -->|/cmd_vel| ESP
    end
    subgraph GCS [GCS laptop]
        RB[rosbridge_websocket :9090] <--> BUS
        WEB[gcs_web_server :8080] -->|page + config.json| BR[Browser: the GUI]
        BR <-->|WebSocket JSON| RB
    end
    BR -->|/gcs/cmd_vel_teleop, /gcs/estop, /gcs/hold, /gcs/heartbeat| MUX
```

The GUI also has a **Demo** mode. A simulated robot inside the page explores a
random maze, finds 3 exits, and delivers 6 objects. The **Maze** switch in the
demo bar picks the size: 3 m × 3 m (6 × 6 cells of 0.5 m) or 5 m × 5 m
(10 × 10 cells, the physical maze's size from proposal 2.3.6). Changing it
starts a new maze, and the choice is remembered. It produces the
*same* messages as the real system, so every tab can be shown without ROS
(for example, in a presentation).

## 2. Running it

```bash
cd ~/ros2_ws && colcon build --symlink-install --packages-select maze_gcs
ros2 launch maze_gcs gcs.launch.py
# open http://localhost:8080   (or http://<GCS laptop IP>:8080 from another device)
```

| Launch argument | Default | What |
|---|---|---|
| `port` | 8080 | HTTP port of the page |
| `rosbridge_port` | 9090 | rosbridge WebSocket port |
| `rosbridge` | true | `false` if rosbridge already runs elsewhere |
| `config` | `config/gcs.yaml` | topic names, robot geometry, limits |
| `test_publisher` | false | fake wheel speeds and battery (see section 6) |
| `fake_base` | false | with `test_publisher`: also fake `/odom` + TF from `/cmd_vel` |
| `fake_imu`, `camera` | false | with `test_publisher`: also fake the IMU / camera + classifier |
| `safety_mux` | false | start `twist_mux` (e-stop, hold, override, link loss) |
| `use_sim_time` | false | |

Typical setups:

```bash
# Gazebo simulation + GUI
ros2 launch maze_sim maze.launch.py explore:=true gui:=false
ros2 launch maze_gcs gcs.launch.py

# Global planner's lightweight simulation (pathfinding-algorithms-global) + GUI
ros2 launch maze_planning sim_lightweight.launch.py rviz:=false
ros2 launch maze_gcs gcs.launch.py test_publisher:=true

# Nothing else running: drive a fake robot with the GUI's joystick
ros2 launch maze_gcs gcs.launch.py test_publisher:=true fake_base:=true fake_imu:=true safety_mux:=true
```

When the page is served by `gcs_web_server`, it starts in **Live** mode and
connects to `ws://<same host>:9090`. You can change the URL in the bar under
the header. The page remembers it.

URL options: `?source=demo|live`, `?mode=dev`, `?tab=wheels`, `?url=ws://192.168.4.1:9090`, `?maze=3|5` (demo maze size in metres).

## 3. The screen

**Header (always visible):** Demo/Live switch, connection status, latency
(Developer mode), Simple/Developer switch, light/dark theme, and the red
**E-STOP**. The Space bar also toggles it.

**Mission strip (always visible):** phase, objects delivered, mission time
against the 30 min limit (NFR-4), exits found, battery, active faults.

| Tab | Shows | Main sources |
|---|---|---|
| Overview | Phase stepper (Explore → Scan → Deliver → Done), what the robot is doing in words, delivered/time/exits/collisions, compact map, **controls**, faults, sensor health | everything |
| Maze map | Occupancy grid, cost map (optional), frontiers, planned delivery route, current Nav2 route, driven path, LiDAR points, exits, objects, robot. Pan/zoom/follow, layer switches, hover details. Developer: TF tree, map metadata | `/map`, `/tf`, `/delivery/*`, `/plan`, `/explore/*` |
| Objects & queue | Delivered / carried / waiting / failed counts, object table (class, exit, state, trip), the planner's step list with distance and time estimates, plan status, first delivery vs later deliveries (proposal 2.7: ≥ 30 % faster) | `/delivery/objects`, `/delivery/plan` |
| Wheels & motors | Each mecanum wheel: speed (m/s), direction (forward/reverse/stopped), measured bar vs commanded mark, top view with arrows; history of all four; commanded-vs-measured per wheel (PID tracking); body velocity from odometry and from the wheels (forward kinematics) | `/joint_states`, `/cmd_vel`, `/odom` |
| LiDAR | Polar plot (front up) with nearest wall, nearest wall front/left/right/back, corridor width and side clearance (NFR-1: ≥ 5 cm), scan rate, history | `/scan` |
| IMU | Heading compass, roll/pitch, accelerations, turn rate, **collision check** (deceleration along the driving direction vs threshold, proposal 2.3.1), collision log | `/imu`, `/cmd_vel` |
| Camera | Live JPEG feed with the classifier's contour, box and label; class, exit, colour, shape, size, confidence, 5-frame confirmation | `/camera/image_raw/compressed`, `/gcs/classification` |
| Power & system | Battery voltage/charge/cells/current, time-to-critical estimate, voltage history; link status, latency vs 500 ms, round trip; faults; exploration status history; task-manager activity log | `/battery_state`, `/explore/status`, `/delivery/mission_status` |
| Topics & logs (Developer only) | Every topic: health, Hz, message count, latency, last message (raw JSON); ROS nodes; topics the GUI publishes; `/rosout` with level and text filter | all |

**Simple vs Developer.** Simple mode shows plain-language explanations ("bars
grow right for forward…") and hides topic names and raw numbers. Developer
mode adds topic names on every card, rad/s and RPM, wheel errors, the TF tree,
map metadata, plan ids and solver, clock offset, and the Topics & logs tab.

**Faults** are worked out by the GUI from what it receives (`store.js`,
`_faults`): e-stop on, link lost, latency > 500 ms, an essential topic (map,
scan, IMU, odom, TF) went silent, battery low/critical, collisions above the
limit (NFR-6), exploration incomplete / return failed, fewer exits than
expected, plan PARTIAL / NO_PLAN, failed objects, over 30 min, and ERROR/FATAL
lines in `/rosout`. Each one has a colour **and** an icon **and** a word.

## 4. Topics, services and messages

All names live in `config/gcs.yaml`, so you can change them without touching
the JavaScript.

### The GUI listens to

| Topic | Type | Used for |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | maze map |
| `/global_costmap/costmap` | `nav_msgs/OccupancyGrid` | optional cost-map layer |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | robot pose: the GUI chains `map → odom → base_link` itself (no tf2_web_republisher needed) |
| `/odom` | `nav_msgs/Odometry` | body velocity; pose fallback if there is no `map` frame |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR tab, map overlay |
| `/imu` | `sensor_msgs/Imu` | IMU tab, collision check |
| `/joint_states` | `sensor_msgs/JointState` | **measured** wheel speeds (velocity, rad/s) |
| `/cmd_vel` | `geometry_msgs/Twist` | **commanded** wheel speeds (inverse kinematics) |
| `/battery_state` | `sensor_msgs/BatteryState` | battery |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | camera |
| `/gcs/classification` | `std_msgs/String` (JSON) | classifier overlay (format below) |
| `/explore/status` | `explore_lite_msgs/ExploreStatus` | phase, exploration faults |
| `/explore/exits`, `/explore/frontier_states` | `explore_lite_msgs/FrontierArray` | exits before they are named, frontiers |
| `/delivery/objects` | `maze_interfaces/DeliveryObjectArray` | objects and their state |
| `/delivery/exits` | `maze_interfaces/ExitBinArray` | named exits |
| `/delivery/plan` | `maze_interfaces/DeliveryPlan` | the queue |
| `/delivery/plan_path`, `/plan` | `nav_msgs/Path` | planned route, current Nav2 route |
| `/delivery/mission_status` | `std_msgs/String` | "what the robot is doing" |
| `/safety/collision` | `std_msgs/String` | optional: each message = one collision |
| `/rosout` | `rcl_interfaces/Log` | log console, error faults |

rosbridge needs `maze_interfaces` and `explore_lite_msgs` built in the same
workspace to decode the `/delivery/*` and `/explore/*` topics. They are not
`package.xml` dependencies on purpose, so `maze_gcs` also builds on branches
that don't have them yet. Those panels then just say "no data".

**Classifier result** (suggested format for the GCS OpenCV node; every field is
optional):

```json
{"object_class": "red_cube", "exit_id": "exit_A", "confidence": 0.93,
 "consistent_frames": 5, "color": "red", "shape": "square", "size_cm": 5.0,
 "image_width": 320, "image_height": 240,
 "bbox": [130, 120, 60, 60], "contour": [[130,120],[190,120],[190,180],[130,180]]}
```

`bbox` and `contour` are in pixels of the image the classifier processed.

### The GUI publishes / calls

| Name | Type | When |
|---|---|---|
| `/gcs/cmd_vel_teleop` | `geometry_msgs/Twist` | 10 Hz while **Manual drive** is on |
| `/gcs/estop` | `std_msgs/Bool` | E-STOP button / Space (re-sent every 1 s) |
| `/gcs/hold` | `std_msgs/Bool` | **Stop / hold** (true), **Resume** / **Start** (false) |
| `/gcs/heartbeat` | `std_msgs/Bool` (false) | 2 Hz while connected |
| `/explore/resume` | `std_msgs/Bool` | Stop → false (pause exploring), Start/Resume → true |
| `/mock_task_manager/start` | `std_srvs/Trigger` | **Start mission** |
| `/task_manager/stop` | `std_srvs/Trigger` | **Stop / hold** (the real task manager should offer it) |
| `/rosapi/get_time` | `rosapi_msgs/GetTime` | every 5 s, clock offset for the latency check |

## 5. Safety path: how the buttons reach the motors

`launch/safety_mux.launch.py` starts **twist_mux**. That is the standard way to
let several sources command one robot, with priorities and locks
(`config/twist_mux.yaml`):

| Input / lock | Topic | Priority | Effect |
|---|---|---|---|
| Nav2 | `/cmd_vel_nav` | 10 | normal autonomous driving |
| GUI manual drive | `/gcs/cmd_vel_teleop` | 100 | beats Nav2 while you drive |
| Hold lock | `/gcs/hold` | 50 | blocks Nav2, still lets you drive by hand |
| Link lock | `/gcs/heartbeat` (10 s timeout) | 200 | GUI gone for 10 s → blocks everything (NFR-8) |
| E-stop lock | `/gcs/estop` | 255 | blocks everything |

twist_mux outputs `/cmd_vel` (plain `Twist`, `use_stamped: false`, which is what
the ESP32 bridge expects).

**One change is needed on the robot for this to work:** Nav2 must publish to
`/cmd_vel_nav` instead of `/cmd_vel`. Otherwise two publishers drive
`/cmd_vel` and the e-stop can't hold. Remap Nav2's velocity output in the
launch file that starts Nav2:

```python
remappings=[('cmd_vel', 'cmd_vel_nav')]   # on the node that publishes Nav2's final cmd_vel
```

Without `safety_mux`, the e-stop and hold are still published and shown, but
nothing enforces them. The **physical e-stop switch** cuts motor power on its
own and stays the real safety device. The GUI e-stop is a software stop.

Tested: with twist_mux running, holding W in the GUI produced `0.12 m/s` on
`/cmd_vel` at 10 Hz. Pressing E-STOP while W was still held produced one zero
command and then nothing until the e-stop was released.

## 6. What the robot side still needs to publish

| Data | Today | To do |
|---|---|---|
| Per-wheel speeds | `motor_comms/PiLogic.py` computes `w_fl … w_rr` but publishes only `/odom` | Publish a `sensor_msgs/JointState` (snippet below) |
| Battery | nothing | A node that reads the LiPo voltage (ESP32 ADC + divider) and publishes `sensor_msgs/BatteryState` |
| Classifier | not written | Publish the JSON above on `/gcs/classification` (or change the type/name in `gcs.yaml`) |
| Stop service | mock only has `start` | Real task manager: `~/start` and `~/stop` as `std_srvs/Trigger` |

Wheel speeds in the ESP32 bridge (add to `MecanumBridgeNode`):

```python
from sensor_msgs.msg import JointState
# __init__:
self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
self.wheel_pos = [0.0] * 4
# publish_odometry(), after w_fl ... w_rr are computed:
js = JointState()
js.header.stamp = current_time.to_msg()
js.name = ['front_left_wheel_joint', 'front_right_wheel_joint',
           'rear_left_wheel_joint', 'rear_right_wheel_joint']   # = robot.wheel_joints in gcs.yaml
for i, w in enumerate((w_fl, w_fr, w_rl, w_rr)):
    self.wheel_pos[i] += w * dt
js.position = list(self.wheel_pos)
js.velocity = [w_fl, w_fr, w_rl, w_rr]      # rad/s, + = rolls the robot forward
self.js_pub.publish(js)
```

Until those exist, `test_publisher:=true` fills the gaps with fake data in the
same message types. The Wheels tab also falls back to the **commanded** speeds
from `/cmd_vel` and says so.

## 7. Code structure

```
maze_gcs/
├── package.xml, setup.py, setup.cfg      ament_python
├── config/
│   ├── gcs.yaml                          ALL topic names, robot geometry, limits (edit this)
│   └── twist_mux.yaml                    priorities and locks (section 5)
├── launch/
│   ├── gcs.launch.py                     rosbridge + rosapi + web server (+ test publisher, + mux)
│   └── safety_mux.launch.py              twist_mux
├── maze_gcs/
│   ├── web_server_node.py                gcs_web_server: serves web/ and /config.json
│   ├── gcs_test_publisher_node.py        gcs_test_publisher: fake wheels, battery, odom, IMU, camera
│   └── kinematics.py                     mecanum formulas (same as the ESP32 and web/js/kinematics.js)
├── web/
│   ├── index.html                        layout: header, strip, tabs, pages
│   ├── css/gcs.css                       theme colours (dark/light), layout
│   ├── vendor/roslib.min.js              roslib 1.4.1 (rosbridge client), bundled for offline use
│   └── js/
│       ├── main.js                       starts everything, tabs, modes, header, render loop
│       ├── config.js                     defaults (= gcs.yaml) and loading /config.json
│       ├── store.js                      THE data model: ingest(topic, msg) → state; faults; phase
│       ├── ros_link.js                   live: subscribes/publishes through rosbridge, clock sync
│       ├── demo_sim.js                   demo: simulated maze + robot, same messages as ROS
│       ├── kinematics.js                 mecanum IK/FK, quaternion helpers
│       ├── widgets/charts.js             time-series chart with hover tooltip, canvas helpers
│       └── views/                        one file per tab (+ map_view.js, controls.js, ui.js)
├── docs/gcs-gui-guide.md                 this file
└── test/test_kinematics.py               pytest
```

**Data flow inside the page.** `RosLink` (live) or `DemoSim` (demo) calls
`store.ingest(key, msg)` for every message. `Store` turns messages into tidy
state: the pose from the TF chain, wheel speeds keyed by wheel, scan sectors,
object state changes and delivery times, and histories for the charts. Every
90 ms `main.js` asks only the **visible** tab to `render()`, which reads that
state. Views never see raw messages. Because the demo and the robot go through
the same `ingest` path, the demo also tests the views.

**Adding a sensor.** (1) Add it to `topics:` in `gcs.yaml` (and `DEFAULTS` in
`config.js`). (2) Add `_on_<key>(msg, t)` to `Store` to keep what you need.
(3) Show it in a view: add a card to an existing tab, or create
`views/<name>.js`, add a `<section id="page-<name>">` and a tab button in
`index.html`, and register it in `main.js`.

## 8. How it was tested

* `pytest test/`: 30 kinematics tests (inverse ↔ forward round trip, wheel
  patterns for forward / strafe / turn).
* Demo mode in headless Chromium: all tabs in both modes and both themes, a
  full mission (explore → 3 exits → 6 deliveries) in both the 3 m and 5 m
  mazes (the 5 m run took about 24 simulated minutes), E-STOP, hold/resume,
  manual drive with keys, simulated bump → collision detected, and no console
  errors.
* Live through rosbridge on ROS 2 Jazzy: `maze_planning`'s
  `sim_lightweight.launch.py` (real `global_planner` and `mock_task_manager`)
  with `gcs.launch.py test_publisher:=true safety_mux:=true`. Map, TF pose,
  `/delivery/objects`, `/delivery/plan`, mission status and wheel speeds all
  showed correctly. The twist_mux manual-drive and e-stop check is in section 5.
* Not tested yet: the real robot and the Gazebo `maze_sim` launch with this GUI.

## 9. Questions you may be asked

* **Why a web page and not RViz?** RViz is good for developers but can't show
  the mission, the queue, faults or plain-language status, and it can't send
  the FR-11 commands. The page runs on any device without installing ROS. RViz
  still works alongside it.
* **Why rosbridge?** It's the standard ROS ↔ browser bridge. It decodes any
  message type, including our own `maze_interfaces`, without extra code. It
  adds about one JSON encode per message. Heavy topics (map, camera) are
  throttled per topic in `gcs.yaml`.
* **How is latency measured?** Every 5 s the GUI asks `rosapi` for ROS time and
  works out the clock offset from the round trip. Latency is then receive time
  + offset − the message's `header.stamp`, averaged per topic and checked
  against 500 ms.
* **How is the robot's pose found?** By chaining TF transforms
  `map → odom → base_link` in the browser (2D). If there is no `map` frame, it
  falls back to `/odom`.
* **What does the collision check do?** While the robot is commanded faster
  than 0.05 m/s, it projects the IMU acceleration onto the commanded direction.
  A deceleration above 4 m/s² counts as a collision (2 s debounce). This is the
  proposal 2.3.1 idea, shown in the GUI. The robot-side check should publish on
  `/safety/collision` too.
* **What happens if the laptop dies?** The heartbeat stops. After 10 s
  twist_mux's link lock blocks all velocity commands, so the robot stops
  (NFR-8).
* **Mission time and delivery times look short.** They start when the GUI first
  sees the mission running. If the GUI is opened mid-run, they count from then.
