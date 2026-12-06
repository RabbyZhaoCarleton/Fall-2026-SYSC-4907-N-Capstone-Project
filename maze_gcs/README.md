# maze_gcs: ground control station GUI

Web dashboard for the maze robot (FR-10, FR-11): maze map, objects and delivery
queue, wheel speeds and directions, LiDAR, IMU, camera, battery, faults, plus
start / stop / E-STOP / manual drive. It talks to ROS 2 through rosbridge.

```bash
colcon build --symlink-install --packages-select maze_gcs
ros2 launch maze_gcs gcs.launch.py          # then open http://localhost:8080
```

No ROS at hand? Open the page with `?source=demo` (or press **Demo**) for a
simulated mission.

Full guide (topics, messages, safety path, code structure, testing):
[docs/gcs-gui-guide.md](docs/gcs-gui-guide.md)
