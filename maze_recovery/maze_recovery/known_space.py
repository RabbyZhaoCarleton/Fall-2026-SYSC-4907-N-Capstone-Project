"""Telling whether the robot stands on mapped ground. No ROS imports.

Inside the maze the lidar maps the floor around the robot within a map update,
so its own cell is known (free) nearly all the time: in runs
2026-12-10_00-39-05 and 00-58-14 it was unknown in 2 of 558 samples, each for
a single sample. Outside the maze, past an exit, the lidar gets no returns and
Hector maps nothing, so the cell stays unknown. Being on unknown ground for a
while after a maze exit was found therefore means the robot has crossed one.
"""

from dataclasses import dataclass
import math


@dataclass
class Grid:
    """An occupancy grid: values -1 (unknown) or 0-100, row-major from origin."""
    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int
    data: list

    def cell(self, x, y):
        """(column, row) of the world point (x, y), or None off the grid."""
        cx = math.floor((x - self.origin_x) / self.resolution)
        cy = math.floor((y - self.origin_y) / self.resolution)
        if 0 <= cx < self.width and 0 <= cy < self.height:
            return cx, cy
        return None

    def value(self, x, y):
        """The value at (x, y); -1 (unknown) off the grid."""
        c = self.cell(x, y)
        return -1 if c is None else self.data[c[1] * self.width + c[0]]


def on_known_ground(grid, x, y, margin=0.0):
    """True if (x, y) and every cell within `margin` metres of it are mapped."""
    c = grid.cell(x, y)
    if c is None:
        return False
    r = int(math.ceil(margin / grid.resolution))
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if (dx * dx + dy * dy) * grid.resolution ** 2 > margin * margin + 1e-12:
                continue
            cx, cy = c[0] + dx, c[1] + dy
            if not (0 <= cx < grid.width and 0 <= cy < grid.height):
                return False
            if grid.data[cy * grid.width + cx] < 0:
                return False
    return True


def mask_has_exits(data):
    """True if a keepout mask (explore_lite's exit mask) marks any cell."""
    return any(v >= 100 for v in data)


class UnknownWatch:
    """True once the robot has been on unknown ground for confirm_time seconds."""

    def __init__(self, confirm_time):
        self.confirm_time = confirm_time
        self.since = None

    def reset(self):
        self.since = None

    def update(self, t, unknown):
        if not unknown:
            self.since = None
            return False
        if self.since is None:
            self.since = t
        return t - self.since >= self.confirm_time

    def duration(self, t):
        return 0.0 if self.since is None else t - self.since
