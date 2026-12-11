#!/usr/bin/env python3
"""Convert an ASCII grid maze into a Gazebo SDF world."""

import os

CELL = 0.5        # cell size in metres (match your physical maze)
THICK = 0.02      # wall thickness
HEIGHT = 0.3      # wall height

# Each cell is 3 characters wide: "+--" for a top wall, "+  " for an opening.
# "|" on the odd lines marks a wall on the cell's left side.
MAZE = """
+--+--+--+--+
|     |     
+  +  +  +--+
|  |     |  |
+  +--+--+  +
|           |
+--+--+  +--+
"""

HEADER = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="maze_world">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>PLANE PLANE</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>PLANE PLANE</size></plane></geometry>
        </visual>
      </link>
    </model>
"""

FOOTER = """  </world>
</sdf>
"""

def wall(name, x, y, sx, sy):
    size = f"{sx:.3f} {sy:.3f} {HEIGHT:.3f}"
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {HEIGHT / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>0.3 0.3 0.6 1</ambient><diffuse>0.3 0.3 0.6 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

def build(maze):
    lines = [l for l in maze.splitlines() if l.strip()]
    walls = []
    for i, line in enumerate(lines):
        if i % 2 == 0:  # horizontal wall line
            row = i // 2
            for c in range(len(line) // 3):
                if line[3 * c + 1 : 3 * c + 3] == "--":
                    x = c * CELL + CELL / 2
                    y = -row * CELL
                    walls.append((x, y, CELL + THICK, THICK))
        else:           # vertical wall line
            row = i // 2
            for c in range(len(line) // 3 + 1):
                if 3 * c < len(line) and line[3 * c] == "|":
                    x = c * CELL
                    y = -(row * CELL + CELL / 2)
                    walls.append((x, y, THICK, CELL + THICK))
    body = "".join(wall(f"wall_{n}", *w) for n, w in enumerate(walls))
    # The plane is centred on the origin (the maze's top-left corner). Keep the
    # original 10 m square, growing it so it reaches 2 m past the far corner.
    extent = max(max(abs(x) + sx / 2, abs(y) + sy / 2) for x, y, sx, sy in walls)
    plane = max(10, 2 * round(extent + 2))
    return HEADER.replace("PLANE", str(plane)) + body + FOOTER

if __name__ == "__main__":
    import argparse

    worlds = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "worlds")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "layout", nargs="?",
        help="text file with an ASCII maze (default: the MAZE in this script)")
    parser.add_argument(
        "-o", "--out",
        help="SDF file to write (default: worlds/<layout name>.sdf, or "
             "worlds/maze.sdf without a layout)")
    args = parser.parse_args()

    if args.layout:
        with open(args.layout) as f:
            # Lines starting with "#" are comments.
            maze = "\n".join(l for l in f.read().splitlines()
                             if not l.lstrip().startswith("#"))
        name = os.path.splitext(os.path.basename(args.layout))[0]
    else:
        maze, name = MAZE, "maze"
    out = args.out or os.path.join(worlds, f"{name}.sdf")
    with open(out, "w") as f:
        f.write(build(maze))
    print(f"Wrote {os.path.normpath(out)}")