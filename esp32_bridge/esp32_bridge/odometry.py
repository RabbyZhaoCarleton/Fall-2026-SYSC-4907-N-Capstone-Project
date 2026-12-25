"""Mecanum wheel odometry from encoder counts. No ROS in here, so it is easy to test.

Wheel order everywhere: front left, front right, rear left, rear right.
"""

import math


def wrap_diff(new, old):
    """new - old for 32-bit counters that may have wrapped around in between."""
    return (new - old + 2**31) % 2**32 - 2**31


class MecanumOdometry:
    """Adds up wheel motion into a pose (x, y, yaw) and gives the body velocity."""

    def __init__(self, radius, half_sum, counts_per_rev):
        self.radius = radius            # m
        self.half_sum = half_sum        # m, (wheelbase + track) / 2
        self.rad_per_count = 2.0 * math.pi / counts_per_rev
        self.x = self.y = self.yaw = 0.0
        self.vx = self.vy = self.wz = 0.0
        self.wheel_angle = [0.0] * 4    # rad
        self.wheel_speed = [0.0] * 4    # rad/s
        self._counts = None
        self._ms = None

    def update(self, ms, counts):
        """Take in the total counts at ESP32 time ms. Returns False if there is no motion
        to compute yet (first message, or the ESP32 restarted and counts from 0 again)."""
        prev_counts, prev_ms = self._counts, self._ms
        self._counts, self._ms = list(counts), ms
        if prev_counts is None:
            return False
        dt = wrap_diff(ms, prev_ms) / 1000.0
        if dt <= 0.0 or dt > 5.0:       # restarted, or a long gap: just start again from here
            return False

        turned = [wrap_diff(c, p) * self.rad_per_count for c, p in zip(counts, prev_counts)]
        fl, fr, rl, rr = turned
        r = self.radius
        # Forward kinematics: the inverse of mecanum.h, averaged over the four wheels.
        dx = r / 4.0 * (fl + fr + rl + rr)
        dy = r / 4.0 * (-fl + fr + rl - rr)
        dyaw = r / (4.0 * self.half_sum) * (-fl + fr - rl + rr)

        # The robot turned while it moved: use the heading halfway through the step.
        mid = self.yaw + dyaw / 2.0
        self.x += dx * math.cos(mid) - dy * math.sin(mid)
        self.y += dx * math.sin(mid) + dy * math.cos(mid)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        self.vx, self.vy, self.wz = dx / dt, dy / dt, dyaw / dt
        self.wheel_angle = [a + t for a, t in zip(self.wheel_angle, turned)]
        self.wheel_speed = [t / dt for t in turned]
        return True


class ClockSync:
    """Converts the ESP32's millisecond clock to the Pi's clock.

    Each message arrives a little late, and by a varying amount (USB sends in
    batches). The *smallest* delay seen is the closest to the truth, so the offset
    follows new minimums at once and otherwise creeps up slowly, which lets it follow
    the two clocks drifting apart (up to 0.1 ms per second).
    """

    DRIFT = 1e-4

    def __init__(self):
        self.offset = None
        self._last = None
        self._elapsed = 0.0     # unwrapped ESP32 time, s

    def to_local(self, ms, now):
        """ESP32 time (ms, 32 bit) and arrival time (s) -> the message's time, s."""
        if self._last is not None:
            step = wrap_diff(ms, self._last) / 1000.0
            if step < -0.5 or step > 60.0:
                self.offset = None      # the ESP32 restarted
                self._elapsed = 0.0
            else:
                self._elapsed += step
                self.offset += self.DRIFT * max(step, 0.0)
        self._last = ms
        delay = now - self._elapsed
        if self.offset is None or delay < self.offset:
            self.offset = delay
        return self._elapsed + self.offset
