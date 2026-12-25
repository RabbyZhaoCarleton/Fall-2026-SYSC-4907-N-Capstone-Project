"""The calculations behind imu_test. No ROS, so they can be tested alone."""

import math

GRAVITY = 9.81


def mean(values):
    return sum(values) / len(values)


def stddev(values):
    m = mean(values)
    return math.sqrt(sum((v - m) ** 2 for v in values) / max(1, len(values) - 1))


def yaw_of(w, x, y, z):
    """Heading of a quaternion, rad."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class YawCounter:
    """Total turning angle, counted past 180 degrees (a full turn gives 360, not 0)."""

    def __init__(self):
        self.total = 0.0
        self._last = None

    def add(self, yaw):
        if self._last is not None:
            d = yaw - self._last
            self.total += math.atan2(math.sin(d), math.cos(d))
        self._last = yaw
        return self.total


def gravity_check(accel, tolerance=0.5, off_axis=1.0):
    """Which way is up, from a resting accelerometer reading (x, y, z) in m/s^2.

    Returns (axis, ok, text), axis being e.g. '+z'. ok means the reading is what
    proposal test 4.1.4c asks for: gravity on ONE axis and about 0 on the other two.
    """
    i = max(range(3), key=lambda k: abs(accel[k]))
    axis = ('+' if accel[i] > 0 else '-') + 'xyz'[i]
    others = [abs(accel[k]) for k in range(3) if k != i]
    error = abs(accel[i]) - GRAVITY
    ok = abs(error) <= tolerance and max(others) <= off_axis
    # Off-axis gravity means the board is tilted: sin(tilt) = off-axis / g.
    tilt = math.degrees(math.asin(min(1.0, math.hypot(*others) / GRAVITY)))
    return axis, ok, (f'up is {axis}: {abs(accel[i]):.2f} m/s^2 (error {error:+.2f}), '
                      f'tilted {tilt:.1f} deg')
