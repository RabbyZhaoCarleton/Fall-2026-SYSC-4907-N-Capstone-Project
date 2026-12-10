"""Small 2D geometry helpers. Angles are in radians unless a name says otherwise."""

import math

import numpy as np


def wrap(angle):
    """Wrap an angle to the range [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(q):
    """Yaw (rotation about z) of a geometry_msgs Quaternion-like object."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Pose2D:
    __slots__ = ('x', 'y', 'yaw')

    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw

    def compose(self, other):
        """Return self * other (apply other in the frame of self)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2D(self.x + c * other.x - s * other.y,
                      self.y + s * other.x + c * other.y,
                      wrap(self.yaw + other.yaw))

    def distance(self, other):
        return math.hypot(self.x - other.x, self.y - other.y)

    def __repr__(self):
        return f'Pose2D({self.x:.3f}, {self.y:.3f}, {math.degrees(self.yaw):.1f} deg)'


def direction_name(bearing):
    """Name a robot-relative bearing (0 = ahead, positive = left)."""
    deg = math.degrees(wrap(bearing))
    names = [(22.5, 'ahead'), (67.5, 'front left'), (112.5, 'left'), (157.5, 'rear left')]
    a = abs(deg)
    if a >= 157.5:
        return 'behind'
    for limit, name in names:
        if a < limit:
            return name.replace('left', 'right') if deg < 0 else name
    return 'behind'


class Footprint:
    """The robot's outline seen from above, and where the lidar sits in it.

    Everything is in the chassis frame (base_link): origin at the chassis centre,
    x forward, y left, metres. The outline is either a rectangle (length x width,
    centred on the origin) or, for configs that only give a radius, a circle. The
    lidar is at (lidar_x, lidar_y) with its axes parallel to the chassis axes.
    """

    def __init__(self, length=None, width=None, radius=None, lidar_x=0.0, lidar_y=0.0):
        if radius is not None:
            self.radius = float(radius)
            if self.radius <= 0:
                raise ValueError(f'robot radius must be positive, got {radius}')
            self.length = self.width = 2.0 * self.radius
        else:
            if length is None or width is None:
                raise ValueError('the robot footprint needs length and width (or radius)')
            self.radius = None
            self.length, self.width = float(length), float(width)
            if self.length <= 0 or self.width <= 0:
                raise ValueError(f'robot length and width must be positive, got {length} x {width}')
        self.lidar_x, self.lidar_y = float(lidar_x), float(lidar_y)
        self.hx, self.hy = self.length / 2.0, self.width / 2.0

    @classmethod
    def from_config(cls, robot, given=None):
        """Build from the merged 'robot' config section. `given` is that section as the
        user's file wrote it: if it has a radius but neither length nor width, it is an
        older config for a round robot, and the lidar sits at the centre unless the file
        also gives lidar_offset."""
        given = given or {}
        if 'radius' in given and 'length' not in given and 'width' not in given:
            ox, oy = given.get('lidar_offset', (0.0, 0.0))
            return cls(radius=given['radius'], lidar_x=ox, lidar_y=oy)
        ox, oy = robot.get('lidar_offset', (0.0, 0.0))
        return cls(length=robot['length'], width=robot['width'], lidar_x=ox, lidar_y=oy)

    @property
    def is_circle(self):
        return self.radius is not None

    @property
    def circumradius(self):
        """Distance from the chassis centre to the farthest point of the outline."""
        return self.radius if self.is_circle else math.hypot(self.hx, self.hy)

    def to_chassis(self, ranges, angles):
        """Lidar readings (range, beam angle in the lidar frame) as chassis-frame x, y."""
        return (self.lidar_x + ranges * np.cos(angles),
                self.lidar_y + ranges * np.sin(angles))

    def clearance(self, x, y):
        """Signed distance from chassis-frame points to the outline: positive outside,
        negative inside. Takes scalars or numpy arrays."""
        x, y = np.asarray(x, dtype=np.float64), np.asarray(y, dtype=np.float64)
        if self.is_circle:
            return np.hypot(x, y) - self.radius
        dx, dy = np.abs(x) - self.hx, np.abs(y) - self.hy
        return (np.hypot(np.maximum(dx, 0.0), np.maximum(dy, 0.0))
                + np.minimum(np.maximum(dx, dy), 0.0))

    def ray_exit(self, angles):
        """Distance from the lidar, along beams at the given lidar-frame angles, to where
        the beam leaves the outline (0 if the lidar is outside it). Takes a scalar or an
        array."""
        a = np.asarray(angles, dtype=np.float64)
        dx, dy = np.cos(a), np.sin(a)
        ox, oy = self.lidar_x, self.lidar_y
        if self.is_circle:
            b = ox * dx + oy * dy
            disc = b * b - (ox * ox + oy * oy - self.radius ** 2)
            return np.maximum(0.0, -b + np.sqrt(np.maximum(disc, 0.0)))
        with np.errstate(divide='ignore', invalid='ignore'):
            tx = np.where(np.abs(dx) > 1e-12, (np.where(dx > 0, self.hx, -self.hx) - ox) / dx, np.inf)
            ty = np.where(np.abs(dy) > 1e-12, (np.where(dy > 0, self.hy, -self.hy) - oy) / dy, np.inf)
        return np.maximum(0.0, np.minimum(tx, ty))

    def closest_point(self, x, y):
        """The point of the outline closest to the chassis-frame point (x, y)."""
        if self.is_circle:
            d = math.hypot(x, y)
            if d < 1e-12:
                return self.radius, 0.0
            return x * self.radius / d, y * self.radius / d
        if abs(x) > self.hx or abs(y) > self.hy:
            return min(max(x, -self.hx), self.hx), min(max(y, -self.hy), self.hy)
        if self.hx - abs(x) < self.hy - abs(y):
            return math.copysign(self.hx, x), y
        return x, math.copysign(self.hy, y)

    def point_at(self, bearing, clearance):
        """The point at this bearing from the chassis centre whose clearance is the given
        value: where the nearest wall is, from its clearance and bearing."""
        c, s = math.cos(bearing), math.sin(bearing)
        if self.is_circle:
            d = max(self.radius + clearance, 0.0)
            return d * c, d * s
        # The clearance grows monotonically along a ray from the centre; bisect.
        lo, hi = 0.0, self.circumradius + max(clearance, 0.0)
        for _ in range(50):
            mid = (lo + hi) / 2.0
            if float(self.clearance(mid * c, mid * s)) < clearance:
                lo = mid
            else:
                hi = mid
        return hi * c, hi * s

    def outline(self, segments=48):
        """Chassis-frame corners of the outline (a polygon for a circle), counterclockwise."""
        if self.is_circle:
            return [(self.radius * math.cos(2 * math.pi * k / segments),
                     self.radius * math.sin(2 * math.pi * k / segments)) for k in range(segments)]
        hx, hy = self.hx, self.hy
        return [(hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)]
