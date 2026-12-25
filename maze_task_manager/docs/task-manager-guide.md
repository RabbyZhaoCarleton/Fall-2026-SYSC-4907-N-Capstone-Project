# Task manager: how it works

The task manager runs the mission (proposal 2.2): wait until the maze is explored, look at the objects, ask the global planner for the best order, drive with Nav2, hand each object over at its exit, repeat until nothing is left. It replaces `mock_task_manager`, which stays available for `maze_planning`'s own simulations.

## 1. Where it sits

```mermaid
flowchart LR
    CL[object_classifier] -->|/gcs/classification| TM[task_manager]
    EXP[explore_lite] -->|/explore/status, /explore/exits| TM
    TM -->|/delivery/objects, /delivery/exits| GP[global_planner]
    TM <-->|get_plan| GP
    TM -->|navigate_to_pose| NAV[Nav2]
    REC[collision_recovery] -->|state, collision| TM
    GUI[GUI] -->|start, stop, hold, e-stop, heartbeat| TM
    TM -->|/delivery/mission_status| GUI
    TM <-->|confirm / reject| OP[Person loading the robot]
```

| Name | Type | What |
|---|---|---|
| `/delivery/objects`, `/delivery/exits` | `maze_interfaces` arrays, latched | what the global planner plans with |
| `/delivery/mission_status` | `std_msgs/String`, latched | one sentence for people |
| `/task_manager/state` | `std_msgs/String`, latched | `WAITING`, `EXPLORING`, `SCANNING`, `PLANNING`, `DRIVING`, `PICKING`, `PLACING`, `PAUSED`, `DONE` |
| `/task_manager/start`, `/stop` | `std_srvs/Trigger` | start or continue; stop |
| `/task_manager/confirm`, `/reject` | `std_srvs/Trigger` | the person's answer when asked to load or unload |
| `/delivery/exit_labels` | `std_msgs/String` (JSON) | `{"exit_id": "exit_A", "x": 1.7, "y": 0.1}`, for a future sign reader |

## 2. The mission

1. **EXPLORING.** Wait for explore_lite to say it is back at the start.
2. **SCANNING.** Drive to the scan pose and collect *confirmed* classifications until nothing new has turned up for 3 s. Sightings of one class within 5 cm are one object.
3. **PLANNING.** Ask the global planner. **Only the first trip is carried out**, then it asks again, so every plan starts from where the robot really is.
4. **DRIVING → PICKING → DRIVING → PLACING.** One object at a time.
5. **DONE.** A summary, and one line per step in `~/maze_runs/mission_<time>.csv` with the estimated and measured time (proposal 2.7).

## 3. Two parts, and why

* `core/mission.py` holds all decisions and has **no ROS in it**. The tests run it with a fake robot, so "Nav2 fails three times, then someone presses stop" takes milliseconds to check.
* `ros/task_manager_node.py` connects it to topics, services and Nav2.

### The gate

Everything that can make the robot wait is a *reason* at one gate (`core/gate.py`). The robot moves only when no reason is left.

| Reason | Comes from | Ends when |
|---|---|---|
| stopped | `~/stop`, or after an e-stop | Start or Resume |
| hold | GUI Stop button | GUI Resume or Start |
| emergency stop | GUI or the switch on the robot | released, **and then** Start |
| connection lost | no GUI heartbeat for 10 s (NFR-8) | the heartbeat returns |
| collision recovery | `collision_recovery` is backing up | it has finished |
| needs help | something failed for good | a person presses Start |

When the gate closes, the Nav2 goal is cancelled at once. When it opens, the mission plans again. An interruption never counts as a failed attempt.

### When something fails

| Problem | What happens |
|---|---|
| Nav2 can't reach a place | 4 attempts, then its objects are marked `FAILED` and the rest goes on |
| ...while carrying an object | also asks a person to take it off the robot |
| Pickup fails (arm) | 5 attempts (proposal 2.3.4), then asks for help |
| Exit not found or not named | asks for help; continuing leaves its objects behind |
| No object recognised | asks for help, then scans again |
| More than 1 collision | stops and asks for help (proposal 2.3.1) |

Why 4 drive attempts? `collision_recovery` frees a stuck robot after 2 failed goals. Giving up at 2 would end the drive just as it is being rescued.

## 4. Without the arm

The arm is on hold, so by default (`manipulator: operator`) the robot asks a person:

> Please put obj_2 (red_cube) on the robot. Then call /task_manager/confirm (or reject).

```bash
ros2 service call /task_manager/confirm std_srvs/srv/Trigger
```

**This means FR-8 (pickup by the arm) isn't met, and the task isn't fully autonomous (NFR-3).** Agree the changed scope with Prof. Shen. When the arm is back, add a class with `pick()` and `place()` to `ros/manipulation.py`; nothing else changes.

## 5. Naming the exits

explore_lite finds *where* exits are, not *which* is exit_A. Nothing reads the bin signs yet, so write rough positions into a file:

```yaml
exits:
  exit_A: {x: 1.75, y: 0.25}
```

The nearest exit really found within 0.6 m gets the name, and its **measured** position is used. A sign reader can publish on `/delivery/exit_labels` later and takes priority over the file.

## 6. Running it

```bash
# simulation: no Gazebo, no hardware
ros2 launch maze_task_manager sim_mission.launch.py
ros2 launch maze_task_manager sim_mission.launch.py manipulator:=operator autostart:=false

# robot (Nav2, SLAM, explore_lite and the classifier already running)
ros2 launch maze_task_manager task_manager.launch.py exits_file:=~/my_exits.yaml
ros2 service call /task_manager/start std_srvs/srv/Trigger
```

Tests: `cd maze_task_manager && python3 -m pytest -q test`

**With the GUI** (`feature/gcs-gui`): its Start button still calls the mock. Change `start_service` in `maze_gcs/config/gcs.yaml` to `/task_manager/start`. Stop, Resume and E-stop already match. The GUI has no Confirm button yet.

## 7. What has and hasn't been tested

* **Tested:** the logic with 22 tests; live on ROS 2 Jazzy in the lightweight simulation, with stop, hold, e-stop, lost link, and collision messages in the middle of drives; and together with the real `object_classifier` on drawn pictures.
* **Not tested:** Gazebo, the real Nav2 and `collision_recovery` nodes (their messages were imitated), and the robot.

## 8. Questions you may be asked

* **Task manager or global planner, who decides what?** The planner answers "what is the fastest order from here?". The task manager decides when to ask, carries the answer out, and handles everything that goes wrong.
* **Why does releasing the e-stop not continue the mission?** Someone may be standing at the robot. It moves only after a deliberate Start.
* **Can it follow an outdated plan?** Object states travel on a topic and plan requests on a service, and ROS doesn't promise which arrives first. So each plan is checked against the real object states, and requested again if it doesn't fit.
* **What if the ground station's laptop dies?** The heartbeat stops, and after 10 s the robot stops and waits.
