"""Path history, driving back along it, and judging when the robot is centred
between two walls. No ROS imports; poses are (x, y, yaw) in the map frame and
scan points are (x, y) in the base frame (x forward, y left).
"""

from dataclasses import dataclass
import math


class PathHistory:
    """Every position the robot has been at, one point per `spacing` metres.

    `points` is the complete record. `trail` is the way back: the same points,
    except that a recovery's backing-up leg is not added and the trail is
    rewound to where the backing up ended. Without that, the next recovery's
    way back would lead to the spot the robot had just backed away from.
    """

    def __init__(self, spacing=0.02):
        self.spacing = spacing
        self.points = []
        self.trail = []

    def add(self, x, y, to_trail=True):
        if self.points:
            px, py = self.points[-1]
            if math.hypot(x - px, y - py) < self.spacing - 1e-9:
                return False
        self.points.append((x, y))
        if to_trail:
            self.trail.append((x, y))
        return True

    def rewind(self, x, y):
        """Cut the trail back to its point nearest (x, y), then end it at (x, y)."""
        if not self.trail:
            self.trail.append((x, y))
            return
        i = min(range(len(self.trail)),
                key=lambda k: math.hypot(self.trail[k][0] - x, self.trail[k][1] - y))
        del self.trail[i + 1:]
        if math.hypot(self.trail[-1][0] - x, self.trail[-1][1] - y) >= self.spacing - 1e-9:
            self.trail.append((x, y))

    def backtrack(self, max_length):
        """The trail from the newest point back, up to max_length metres long."""
        path, length = [], 0.0
        for p in reversed(self.trail):
            if path:
                length += math.hypot(p[0] - path[-1][0], p[1] - path[-1][1])
                if length > max_length:
                    break
            path.append(p)
        return path


@dataclass
class FollowerParams:
    lookahead: float = 0.10        # m
    speed: float = 0.08            # m/s
    turn_gain: float = 1.5         # rad/s per rad of heading error
    max_turn_rate: float = 0.6     # rad/s
    turn_in_place: float = math.radians(60.0)  # heading error above which it only turns
    end_tolerance: float = 0.03    # m from the last path point that counts as reached


class PathFollower:
    """Pure pursuit along a path, driving backwards (reverse=True) or forwards.

    reverse=None picks the direction at the first step: backwards if the first
    target is behind the robot, so it doesn't turn round in a corridor.
    """

    def __init__(self, path, reverse=True, params=None):
        self.path = list(path)
        self.reverse = reverse
        self.p = params or FollowerParams()
        self.index = 0

    def step(self, x, y, yaw):
        """Returns (linear x, angular z, finished)."""
        p = self.p
        if not self.path:
            return 0.0, 0.0, True
        last = len(self.path) - 1
        while self.index < last and math.hypot(self.path[self.index][0] - x,
                                               self.path[self.index][1] - y) < p.lookahead:
            self.index += 1
        tx, ty = self.path[self.index]
        if self.index == last and math.hypot(tx - x, ty - y) < p.end_tolerance:
            return 0.0, 0.0, True
        dx, dy = tx - x, ty - y
        px = math.cos(yaw) * dx + math.sin(yaw) * dy
        py = -math.sin(yaw) * dx + math.cos(yaw) * dy
        if self.reverse is None:
            self.reverse = px < 0.0
        if self.reverse:
            # angle from the robot's rear (-x) to the target; turning by +w swings
            # the direction of travel towards a target at +alpha
            alpha = math.atan2(-py, -px)
            sign = -1.0
        else:
            alpha = math.atan2(py, px)
            sign = 1.0
        w = max(-p.max_turn_rate, min(p.max_turn_rate, p.turn_gain * alpha))
        if abs(alpha) > p.turn_in_place:
            return 0.0, w, False
        return sign * p.speed * max(0.3, math.cos(alpha)), w, False


@dataclass
class WallDistances:
    front: float = None
    back: float = None
    left: float = None
    right: float = None


def wall_distances(points, half_length, half_width, band=0.06):
    """Distance from the robot's centre to the nearest point straight ahead,
    behind, left and right, looking along a band `band` metres either side of
    the robot's centre lines."""
    d = WallDistances()
    for x, y in points:
        if abs(y) <= band:
            if x > 0 and (d.front is None or x < d.front):
                d.front = x
            elif x < 0 and (d.back is None or -x < d.back):
                d.back = -x
        if abs(x) <= band:
            if y > 0 and (d.left is None or y < d.left):
                d.left = y
            elif y < 0 and (d.right is None or -y < d.right):
                d.right = -y
    return d


def is_centred(d, wall_range, tolerance):
    """True when the robot has walls on two opposite sides (both closer than
    wall_range) and is equally far from them, within tolerance. Every opposite
    pair that has both walls in range must be balanced."""
    pairs = [(d.left, d.right), (d.front, d.back)]
    seen = False
    for a, b in pairs:
        if a is None or b is None or a > wall_range or b > wall_range:
            continue
        seen = True
        if abs(a - b) > tolerance:
            return False
    return seen


def near_cell_centre(x, y, cell_size, origin_x, origin_y, tolerance):
    """True within tolerance (each axis) of a maze cell's centre: the point
    equally far from the cell's four wall lines, whether walls stand on them
    or not. origin is any cell corner."""
    def off(v, o):
        rel = (v - o) / cell_size
        return abs(rel - (math.floor(rel) + 0.5)) * cell_size
    return off(x, origin_x) <= tolerance and off(y, origin_y) <= tolerance


def cell_centre(x, y, cell_size, origin_x, origin_y):
    """Centre of the maze cell that (x, y) is in. origin is any cell corner."""
    def centre(v, o):
        return o + (math.floor((v - o) / cell_size) + 0.5) * cell_size
    return centre(x, origin_x), centre(y, origin_y)


def distance_along(points, direction, half_length, half_width):
    """Distance from the robot's centre to the nearest scan point ahead in
    `direction` (unit vector, base frame), within the strip the robot sweeps
    moving that way. None if there is none."""
    ux, uy = direction
    across = abs(uy) * half_length + abs(ux) * half_width
    best = None
    for x, y in points:
        a = x * ux + y * uy
        if a <= 0.0 or abs(-x * uy + y * ux) > across:
            continue
        if best is None or a < best:
            best = a
    return best


def obstacle_ahead(points, direction, half_length, half_width, reach=0.05, margin=0.02):
    """True if a scan point lies in the strip just ahead of the robot's outline
    in the travel direction (unit vector in the base frame): something the lidar
    can see is touching or about to touch the robot."""
    ux, uy = direction
    # the outline's extent along and across the travel direction
    along = abs(ux) * half_length + abs(uy) * half_width
    across = abs(uy) * half_length + abs(ux) * half_width
    for x, y in points:
        a = x * ux + y * uy
        c = -x * uy + y * ux
        if along - margin <= a <= along + reach and abs(c) <= across + margin:
            return True
    return False
