"""A maze's files: ASCII layout (AR2), Gazebo world (AR1, AR9), preview (AR14).

The layout uses the format of maze_sim/layouts/*.txt and make_maze.py: each
cell is 3 characters wide, "+--" is a top wall and "+  " an opening, and "|"
on the odd lines is a wall on a cell's left side. Lines starting with "#" are
comments.

The world uses make_maze.py's plugins and its wall geometry: walls are boxes
centred on the grid lines, CELL + THICK long. The walls are computed from the
layout text with make_maze.py's own algorithm, so the two always agree. Only
the ground plane differs: it covers the maze plus the lidar range + 0.5 m on
every side (AR9), where make_maze.py uses a fixed 10 m x 10 m plane.

With the proposal's mission features (params.py) the world also gets:
  * a random height for every wall (wall_height_max),
  * a collection bin outside each exit, with a coloured sign facing the maze
    (object_classes). Gazebo cannot draw text or QR codes without image
    textures, so the class colour stands in for the sign; the label text is in
    maze.json and scenario.yaml,
  * the objects, waiting around the robot in the start cell. They are visual
    only (no collision): the camera can see them, the lidar and the robot's
    wheels cannot, so they never get in the way of exploration. Picking them up
    is not simulated here.
Without those features the world is exactly as before.
"""

import math
import random
import struct
import zlib

from .params import (BIN_DEPTH, BIN_GAP, BIN_HEIGHT, BIN_WIDTH, DROP_OFFSET, OBJECT_SIZE)

WORLD_NAME = 'maze_world'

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
      <pose>{px:.3f} {py:.3f} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{sx:.3f} {sy:.3f}</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{sx:.3f} {sy:.3f}</size></plane></geometry>
        </visual>
      </link>
    </model>
"""

FOOTER = """  </world>
</sdf>
"""


# ------------------------------------------------------------------ layout
def layout_lines(maze):
    lines = []
    for r in range(maze.rows + 1):
        lines.append('+' + ''.join(('--' if maze.h[r][c] else '  ') + '+'
                                   for c in range(maze.columns)))
        if r < maze.rows:
            lines.append(''.join(('|' if maze.v[r][c] else ' ') + '  '
                                 for c in range(maze.columns))
                         + ('|' if maze.v[r][maze.columns] else ' '))
    return lines


def layout_is_parseable(maze):
    """make_maze.py drops blank lines, so a wall line with no wall at all would be lost."""
    return all(line.strip() for line in layout_lines(maze))


def layout_text(maze, comments=()):
    head = ''.join(f'# {c}\n' if c else '#\n' for c in comments)
    return head + '\n'.join(layout_lines(maze)) + '\n'


def strip_comments(text):
    return '\n'.join(l for l in text.splitlines() if not l.lstrip().startswith('#'))


# ------------------------------------------------------------------ walls
def walls_from_layout(text, cell, thick):
    """(x, y, sx, sy) of every wall box, exactly as make_maze.py's build() places them."""
    lines = [l for l in strip_comments(text).splitlines() if l.strip()]
    walls = []
    for i, line in enumerate(lines):
        if i % 2 == 0:  # horizontal wall line
            row = i // 2
            for c in range(len(line) // 3):
                if line[3 * c + 1: 3 * c + 3] == '--':
                    walls.append((c * cell + cell / 2, -row * cell, cell + thick, thick))
        else:           # vertical wall line
            row = i // 2
            for c in range(len(line) // 3 + 1):
                if 3 * c < len(line) and line[3 * c] == '|':
                    walls.append((c * cell, -(row * cell + cell / 2), thick, cell + thick))
    return walls


def wall_model(name, x, y, sx, sy, height):
    size = f'{sx:.3f} {sy:.3f} {height:.3f}'
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {height / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>0.3 0.3 0.6 1</ambient><diffuse>0.3 0.3 0.6 1</diffuse></material>
        </visual>
      </link>
    </model>
"""


def ground_plane(columns, rows, pitch, thick, margin):
    width, length = columns * pitch, rows * pitch
    return {'center': (width / 2, -length / 2),
            'size': (width + thick + 2 * margin, length + thick + 2 * margin)}


def wall_heights(params, seed, count):
    """Height of each of `count` walls (m), in the order of walls_from_layout().

    All walls are wall_height unless wall_height_max is larger; then each wall
    gets its own height, uniform between the two and rounded to 1 cm (proposal
    2.3.6: cardboard walls 25-35 cm tall). A random.Random of its own, seeded
    from the maze seed, keeps the maze's own random numbers untouched.
    """
    if not params.varied_wall_heights:
        return [params.wall_height] * count
    rng = random.Random(f'wall-heights:{int(seed)}')
    low, high = params.wall_height, params.wall_height_max
    return [round(rng.uniform(low, high), 2) for _ in range(count)]


def world_sdf(text, pitch, thick, height, plane, heights=None, extra=''):
    """The Gazebo world. `heights` (one per wall) overrides `height`; `extra` is
    more SDF models (bins, objects) added after the walls."""
    walls = walls_from_layout(text, pitch, thick)
    if heights is None:
        heights = [height] * len(walls)
    body = ''.join(wall_model(f'wall_{n}', *w, hgt)
                   for n, (w, hgt) in enumerate(zip(walls, heights)))
    (px, py), (sx, sy) = plane['center'], plane['size']
    return HEADER.format(px=px, py=py, sx=sx, sy=sy) + body + extra + FOOTER


# ------------------------------------------------------------------ mission props
# Colour names that may appear in a class name ("red_cube"), as RGB 0-1. A class
# without one gets the next colour of PALETTE.
NAMED_COLOURS = {
    'red': (0.85, 0.15, 0.15), 'green': (0.18, 0.65, 0.25), 'blue': (0.15, 0.35, 0.85),
    'yellow': (0.95, 0.85, 0.15), 'orange': (0.95, 0.55, 0.10), 'purple': (0.55, 0.25, 0.70),
    'white': (0.95, 0.95, 0.95), 'black': (0.10, 0.10, 0.10), 'pink': (0.95, 0.50, 0.70),
}
PALETTE = [(0.12, 0.47, 0.71), (1.0, 0.50, 0.05), (0.17, 0.63, 0.17), (0.84, 0.15, 0.16),
           (0.58, 0.40, 0.74), (0.55, 0.34, 0.29)]
# Shape words that may appear in a class name, and the SDF geometry for each.
SHAPES = {'cube': 'box', 'box': 'box', 'block': 'box', 'cylinder': 'cylinder',
          'can': 'cylinder', 'sphere': 'sphere', 'ball': 'sphere', 'prism': 'prism',
          'triangle': 'prism', 'pyramid': 'prism'}


def class_colour(name, index):
    for word in str(name).lower().replace('-', '_').split('_'):
        if word in NAMED_COLOURS:
            return NAMED_COLOURS[word]
    return PALETTE[index % len(PALETTE)]


def class_shape(name):
    for word in str(name).lower().replace('-', '_').split('_'):
        if word in SHAPES:
            return SHAPES[word]
    return 'box'


def exit_label(index):
    """The sign text of exit i: EXIT A, EXIT B, ... (proposal Figure 1)."""
    letters = ''
    i = index
    while True:
        letters = chr(ord('A') + i % 26) + letters
        i = i // 26 - 1
        if i < 0:
            return f'EXIT {letters}'


def outward(side):
    """Unit vector pointing out of the maze through an opening on `side`."""
    return {'top': (0.0, 1.0), 'bottom': (0.0, -1.0),
            'left': (-1.0, 0.0), 'right': (1.0, 0.0)}[side]


def bin_pose(maze, side, c, r):
    """(x, y, yaw) of the bin behind an exit; yaw points from the bin into the maze."""
    gx, gy = exit_gap_centre(maze, side, c, r)
    ox, oy = outward(side)
    d = maze.params.wall_thickness / 2 + BIN_GAP + BIN_DEPTH / 2
    return gx + ox * d, gy + oy * d, math.atan2(-oy, -ox)


def drop_pose(maze, side, c, r):
    """(x, y, yaw) where the robot drops an object: DROP_OFFSET in front of the exit,
    inside the maze, facing out (proposal 2.3.4)."""
    gx, gy = exit_gap_centre(maze, side, c, r)
    ox, oy = outward(side)
    return gx - ox * DROP_OFFSET, gy - oy * DROP_OFFSET, math.atan2(oy, ox)


def object_poses(maze, count, footprint_radius=0.105):
    """(x, y) of `count` objects on a ring around the robot in the start cell.

    The first object is on the entrance side (or straight ahead, +x, with no
    entrance) and the rest follow anticlockwise, evenly spread, so the robot's
    camera can scan them all by turning on the spot (proposal 2.3.3).
    """
    if count <= 0:
        return []
    cx, cy = cell_centre(maze, *maze.start)
    radius = maze.params.object_ring_radius(footprint_radius)
    if maze.entrance is not None:
        ox, oy = outward(maze.entrance[0])
        first = math.atan2(oy, ox)
    else:
        first = 0.0
    step = 2 * math.pi / count
    return [(round(cx + radius * math.cos(first + k * step), 4),
             round(cy + radius * math.sin(first + k * step), 4)) for k in range(count)]


def _material(rgb):
    col = f'{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} 1'
    return f'<material><ambient>{col}</ambient><diffuse>{col}</diffuse></material>'


def _geometry(shape, size):
    if shape == 'cylinder':
        return f'<cylinder><radius>{size / 2:.3f}</radius><length>{size:.3f}</length></cylinder>'
    if shape == 'sphere':
        return f'<sphere><radius>{size / 2:.3f}</radius></sphere>'
    if shape == 'prism':
        # Plain SDF has no triangular prism without a mesh file. Stand-in: a
        # half-height slab (turned 45 degrees in object_model), so its outline
        # at least differs from the cube's. Replace with a mesh of the real
        # 3D-printed part when the vision tests need the true shape.
        return f'<box><size>{size:.3f} {size:.3f} {size / 2:.3f}</size></box>'
    return f'<box><size>{size:.3f} {size:.3f} {size:.3f}</size></box>'


def bin_model(name, x, y, yaw, rgb):
    """A bin: a box below the lidar, with a sign panel on the face toward the maze."""
    sign = BIN_DEPTH / 2 + 0.003   # panel 3 mm proud of the bin's front face (its +x)
    box = f'<box><size>{BIN_DEPTH:.3f} {BIN_WIDTH:.3f} {BIN_HEIGHT:.3f}</size></box>'
    panel = f'<box><size>0.004 {BIN_WIDTH * 0.8:.3f} {BIN_HEIGHT * 0.8:.3f}</size></box>'
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>
      <link name="link">
        <pose>0 0 {BIN_HEIGHT / 2:.3f} 0 0 0</pose>
        <collision name="collision"><geometry>{box}</geometry></collision>
        <visual name="visual">
          <geometry>{box}</geometry>
          {_material((0.35, 0.35, 0.35))}
        </visual>
        <visual name="sign">
          <pose>{sign:.3f} 0 0 0 0 0</pose>
          <geometry>{panel}</geometry>
          {_material(rgb)}
        </visual>
      </link>
    </model>
"""


def object_model(name, x, y, shape, rgb):
    """An object waiting at the entrance: visual only, so it never blocks the robot."""
    yaw = math.pi / 4 if shape == 'prism' else 0.0
    z = OBJECT_SIZE / 4 if shape == 'prism' else OBJECT_SIZE / 2   # resting on the floor
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <visual name="visual">
          <geometry>{_geometry(shape, OBJECT_SIZE)}</geometry>
          {_material(rgb)}
        </visual>
      </link>
    </model>
"""


def mission_props(maze, footprint_radius=0.105):
    """Bins and objects of a maze, as (sdf text, bins list, objects list).

    Empty when the maze has no object classes.
    """
    classes = list(maze.params.object_classes)
    if not classes:
        return '', [], []
    colours = {name: class_colour(name, i) for i, name in enumerate(classes)}
    sdf, bins, objects = [], [], []
    for i, ((side, c, r), cls) in enumerate(zip(maze.exits, maze.exit_classes)):
        x, y, yaw = bin_pose(maze, side, c, r)
        name = f'bin_{chr(ord("a") + i % 26)}{i // 26 or ""}'
        sdf.append(bin_model(name, x, y, yaw, colours[cls]))
        bins.append({'model': name, 'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 4)})
    # Objects: objects_per_class of each class, interleaved (A, B, C, A, B, C...)
    # so neighbours on the ring differ, as a real mixed pile would.
    order = [cls for _ in range(max(maze.params.objects_per_class, 0)) for cls in classes]
    poses = object_poses(maze, len(order), footprint_radius)
    for k, ((x, y), cls) in enumerate(zip(poses, order)):
        name = f'object_{k + 1}'
        shape = class_shape(cls)
        sdf.append(object_model(name, x, y, shape, colours[cls]))
        objects.append({'id': f'obj_{k + 1}', 'model': name, 'class': cls, 'shape': shape,
                        'x': x, 'y': y})
    return ''.join(sdf), bins, objects


# ------------------------------------------------------------------ preview
# Colors follow maze_monitor's style.py: black walls (reality), green exits,
# blue start (where the mission returns to), white free space.
WHITE = (255, 255, 255)
WALL = (0x21, 0x21, 0x21)
EXIT = (0x2e, 0x7d, 0x32)
START = (0x15, 0x65, 0xc0)
FRAME = (0xd8, 0xd8, 0xd8)
ENTRANCE = (0x15, 0x65, 0xc0)   # the start's blue: the entrance belongs to the start


class Canvas:
    def __init__(self, w, h, bg=WHITE):
        self.w, self.h = w, h
        self.px = bytearray(bytes(bg) * (w * h))

    def rect(self, x0, y0, x1, y1, color):
        x0, x1 = sorted((int(round(x0)), int(round(x1))))
        y0, y1 = sorted((int(round(y0)), int(round(y1))))
        x0, y0 = max(x0, 0), max(y0, 0)
        x1, y1 = min(x1, self.w), min(y1, self.h)
        if x1 <= x0 or y1 <= y0:
            return
        row = bytes(color) * (x1 - x0)
        for y in range(y0, y1):
            i = (y * self.w + x0) * 3
            self.px[i:i + len(row)] = row

    def disc(self, cx, cy, radius, color):
        r2 = radius * radius
        for y in range(int(cy - radius), int(cy + radius) + 1):
            for x in range(int(cx - radius), int(cx + radius) + 1):
                if 0 <= x < self.w and 0 <= y < self.h and (x - cx) ** 2 + (y - cy) ** 2 <= r2:
                    i = (y * self.w + x) * 3
                    self.px[i:i + 3] = bytes(color)

    def png(self):
        raw = bytearray()
        stride = self.w * 3
        for y in range(self.h):
            raw.append(0)
            raw += self.px[y * stride:(y + 1) * stride]

        def chunk(tag, data):
            body = tag + data
            return struct.pack('>I', len(data)) + body + struct.pack('>I', zlib.crc32(body))
        return (b'\x89PNG\r\n\x1a\n'
                + chunk(b'IHDR', struct.pack('>IIBBBBB', self.w, self.h, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(bytes(raw), 9))
                + chunk(b'IEND', b''))


def preview_png(maze, walls, size=360):
    """A small picture of the maze: walls, exits and start (deterministic bytes)."""
    p = maze.params
    pitch, thick = p.pitch, p.wall_thickness
    width, length = maze.columns * pitch, maze.rows * pitch
    border = 12
    scale = (size - 2 * border) / max(width, length)
    w = int(round(width * scale)) + 2 * border
    h = int(round(length * scale)) + 2 * border
    cv = Canvas(w, h)
    def to_px(x, y):
        return border + x * scale, border + (-y) * scale
    t = max(thick * scale, 2.0)
    for x, y, sx, sy in walls:
        cx, cy = to_px(x, y)
        hw = max(sx * scale, t) / 2
        hh = max(sy * scale, t) / 2
        cv.rect(cx - hw, cy - hh, cx + hw, cy + hh, WALL)
    classes = list(p.object_classes)
    openings = [((side, c, r), _exit_colour(classes, cls))
                for (side, c, r), cls in zip(maze.exits, maze.exit_classes)]
    if maze.entrance is not None:
        openings.append((tuple(maze.entrance), None))
    for (side, c, r), colour in openings:
        gx, gy = exit_gap_centre(maze, side, c, r)
        cx, cy = to_px(gx, gy)
        half = pitch * scale * 0.4
        bar = max(t, 3.0)
        # Exits are solid bars; the entrance is a dashed blue bar, so it reads as
        # part of the start and never as an exit (even next to a blue class).
        pieces = [(-half, half)] if colour is not None else \
            [(-half + k * half / 2.5, -half + k * half / 2.5 + half / 5) for k in range(5)]
        for a, b in pieces:
            if side in ('top', 'bottom'):
                cv.rect(cx + a, cy - bar / 2, cx + b, cy + bar / 2, colour or ENTRANCE)
            else:
                cv.rect(cx - bar / 2, cy + a, cx + bar / 2, cy + b, colour or ENTRANCE)
    sx, sy = cell_centre(maze, *maze.start)
    cx, cy = to_px(sx, sy)
    cv.disc(cx, cy, max(pitch * scale * 0.22, 3.0), START)
    return cv.png()


def _exit_colour(classes, cls):
    """Green for a plain exit; the class colour (0-255) for an exit with a bin."""
    if cls is None:
        return EXIT
    rgb = class_colour(cls, classes.index(cls))
    return tuple(int(round(v * 255)) for v in rgb)


# ------------------------------------------------------------------ geometry
def cell_centre(maze, c, r):
    pitch = maze.params.pitch
    return c * pitch + pitch / 2, -(r * pitch + pitch / 2)


def exit_gap_centre(maze, side, c, r):
    pitch = maze.params.pitch
    if side == 'top':
        return c * pitch + pitch / 2, 0.0
    if side == 'bottom':
        return c * pitch + pitch / 2, -maze.rows * pitch
    if side == 'left':
        return 0.0, -(r * pitch + pitch / 2)
    return maze.columns * pitch, -(r * pitch + pitch / 2)


def free_area(maze):
    """Floor area inside the outer walls not covered by inner walls (m²)."""
    p = maze.params
    pitch, t = p.pitch, p.wall_thickness
    interior = (maze.columns * pitch - t) * (maze.rows * pitch - t)
    segments = 0
    posts = set()
    for r in range(1, maze.rows):
        for c in range(maze.columns):
            if maze.h[r][c]:
                segments += 1
                for pc in (c, c + 1):
                    if 0 < pc < maze.columns:
                        posts.add((pc, r))
    for r in range(maze.rows):
        for c in range(1, maze.columns):
            if maze.v[r][c]:
                segments += 1
                for pr in (r, r + 1):
                    if 0 < pr < maze.rows:
                        posts.add((c, pr))
    return interior - segments * (pitch - t) * t - len(posts) * t * t
