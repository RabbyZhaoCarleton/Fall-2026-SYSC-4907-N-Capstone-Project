"""Camera geometry: from a pixel to a point on the floor (proposal 2.3.4).

Frames: the robot's base frame has x forward, y left, z up, with the floor at z = 0. The
camera sits at (x, y, z) in it and looks forward, tilted down by `pitch`.
"""

import math
from dataclasses import dataclass


@dataclass
class Camera:
    """Pinhole camera and where it is mounted. Lengths in m, angles in rad."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    x: float = 0.0
    y: float = 0.0
    z: float = 0.15
    pitch: float = 0.0      # downward tilt

    @classmethod
    def from_fov(cls, width, height, hfov_deg, **mount):
        """For an uncalibrated camera: square pixels, optical centre in the middle."""
        f = width / 2.0 / math.tan(math.radians(hfov_deg) / 2.0)
        return cls(width, height, f, f, width / 2.0, height / 2.0, **mount)

    def scaled(self, width, height):
        """The same camera for a resized image."""
        sx, sy = width / self.width, height / self.height
        return Camera(width, height, self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy,
                      self.x, self.y, self.z, self.pitch)

    def ray(self, u, v):
        """Direction of pixel (u, v) in the base frame (not normalised; depth 1)."""
        right, down = (u - self.cx) / self.fx, (v - self.cy) / self.fy
        s, c = math.sin(self.pitch), math.cos(self.pitch)
        return c - down * s, -right, -s - down * c

    def floor_point(self, u, v):
        """Where the pixel's ray meets the floor: (x, y, depth), or None at or above the horizon.

        P = O + t d with P_z = 0 gives t = -O_z / d_z. Because the ray has depth 1, t is
        also the distance along the camera's viewing direction, which turns pixel sizes
        into metres: size = pixels * t / f.
        """
        dx, dy, dz = self.ray(u, v)
        if dz >= -1e-6:
            return None
        t = -self.z / dz
        return self.x + t * dx, self.y + t * dy, t

    def project(self, px, py, pz):
        """Base-frame point -> pixel (u, v). The inverse of ray()."""
        dx, dy, dz = px - self.x, py - self.y, pz - self.z
        s, c = math.sin(self.pitch), math.cos(self.pitch)
        depth = c * dx - s * dz
        return (self.cx + self.fx * -dy / depth,
                self.cy + self.fy * (-s * dx - c * dz) / depth)
