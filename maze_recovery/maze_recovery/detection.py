"""Collision detection from the IMU and the velocity command. No ROS imports.

CollisionDetector compares the IMU's acceleration with the acceleration the
current movement command should produce. The drive ramps every command at a
fixed rate (MecanumDrive in the simulation: 1 m/s^2), so the detector runs the
same ramp to know the speed the robot should have (v_ref) and the acceleration
it should feel. A collision shows up as deceleration along the direction of
travel that the command does not explain.

StallDetector catches the slow bumps the IMU barely feels: the command keeps
asking for motion but the lidar ranges do not change.
"""

from collections import deque
from dataclasses import dataclass
import math


@dataclass
class DetectorParams:
    drive_max_accel: float = 1.0           # m/s^2, the drive's ramp per axis
    min_speed: float = 0.03                # m/s of v_ref below which nothing is judged
    window: float = 0.03                   # s, moving average of the acceleration residual
    decel_threshold: float = 1.5           # m/s^2 unexplained deceleration ...
    decel_threshold_per_speed: float = 4.0  # ... plus this per m/s of v_ref ...
    decel_threshold_per_turn_rate: float = 1.0  # ... plus this per rad/s of turning
    bias_still_time: float = 0.5           # s standing still before the bias is learned
    bias_rate: float = 0.02                # bias low-pass factor per IMU sample


@dataclass
class Reading:
    excess_decel: float   # m/s^2 of deceleration along travel the command doesn't explain
    threshold: float      # m/s^2 it must exceed
    speed: float          # m/s, |v_ref|
    collided: bool


def _ramp(current, target, max_step):
    if target > current:
        return min(target, current + max_step)
    return max(target, current - max_step)


class CollisionDetector:
    """Feed it the command (set_command) and every IMU sample (update)."""

    def __init__(self, params=None):
        self.p = params or DetectorParams()
        self.cmd = (0.0, 0.0, 0.0)          # vx, vy, wz commanded
        self.v_ref = (0.0, 0.0)             # vx, vy the drive should have reached
        self.bias = (0.0, 0.0)
        self._residuals = deque()           # (t, rx, ry)
        self._last_t = None
        self._still_since = None

    def set_command(self, vx, vy, wz):
        self.cmd = (vx, vy, wz)

    def reset(self, keep_speed=False):
        """Forget the residual history (after a recovery); optionally keep v_ref."""
        self._residuals.clear()
        if not keep_speed:
            self.v_ref = (self.cmd[0], self.cmd[1])

    def direction(self):
        """Unit vector of v_ref in the base frame, or None when (nearly) still."""
        s = math.hypot(*self.v_ref)
        if s < 1e-6:
            return None
        return (self.v_ref[0] / s, self.v_ref[1] / s)

    def update(self, t, ax, ay, wz):
        """One IMU sample: t in s, ax/ay in m/s^2 in the base frame, wz in rad/s."""
        p = self.p
        if self._last_t is None or t <= self._last_t or t - self._last_t > 0.2:
            self._last_t = t
            self._residuals.clear()
            return Reading(0.0, 0.0, math.hypot(*self.v_ref), False)
        dt = t - self._last_t
        self._last_t = t

        old = self.v_ref
        step = p.drive_max_accel * dt
        self.v_ref = (_ramp(old[0], self.cmd[0], step), _ramp(old[1], self.cmd[1], step))
        vx, vy = self.v_ref
        # Expected body-frame acceleration: the ramp plus the centripetal part of
        # turning while moving (omega x v).
        ex = (vx - old[0]) / dt - wz * vy
        ey = (vy - old[1]) / dt + wz * vx

        speed = math.hypot(vx, vy)
        cmd_still = abs(self.cmd[0]) < 1e-3 and abs(self.cmd[1]) < 1e-3 and abs(self.cmd[2]) < 1e-3
        if cmd_still and speed < 1e-3 and abs(wz) < 0.02:
            if self._still_since is None:
                self._still_since = t
            if t - self._still_since >= p.bias_still_time:
                k = p.bias_rate
                self.bias = (self.bias[0] + k * (ax - self.bias[0]),
                             self.bias[1] + k * (ay - self.bias[1]))
        else:
            self._still_since = None

        rx = ax - self.bias[0] - ex
        ry = ay - self.bias[1] - ey
        self._residuals.append((t, rx, ry))
        while self._residuals and self._residuals[0][0] < t - p.window:
            self._residuals.popleft()

        threshold = (p.decel_threshold + p.decel_threshold_per_speed * speed
                     + p.decel_threshold_per_turn_rate * abs(wz))
        if speed < p.min_speed:
            return Reading(0.0, threshold, speed, False)
        n = len(self._residuals)
        mx = sum(r[1] for r in self._residuals) / n
        my = sum(r[2] for r in self._residuals) / n
        ux, uy = vx / speed, vy / speed
        excess = -(mx * ux + my * uy)
        return Reading(excess, threshold, speed, excess > threshold)


@dataclass
class StallParams:
    travel: float = 0.08          # m the command must ask for before judging
    beam_change: float = 0.04     # m; a beam whose range changed more than this moved
    min_changed_beams: int = 5    # fewer changed beams than this: the robot is stuck
    min_compared_beams: int = 30  # fewer beams valid in both scans: can't tell
    min_speed: float = 0.03       # m/s


class StallDetector:
    """Feed it each scan with the commanded velocity (v_ref) at that time.

    A beam that hits a wall parallel to the motion reads the same wherever the
    robot is along that wall, so the mean change says little in a corridor.
    Instead it counts beams, anywhere around the robot, whose range changed by
    clearly more than the lidar noise: walls across the direction of travel and
    wall ends give many when the robot moves, and a pinned robot gives none.
    """

    def __init__(self, params=None):
        self.p = params or StallParams()
        self.reset()

    def reset(self):
        self._ref = None          # the reference scan
        self._ref_dir = None
        self._travel = 0.0
        self._last_t = None

    def update(self, t, scan, v_ref):
        """scan: (angle_min, angle_increment, ranges, range_min, range_max).

        Returns True when the robot is judged stuck.
        """
        p = self.p
        dt = 0.0 if self._last_t is None else max(0.0, t - self._last_t)
        self._last_t = t
        speed = math.hypot(*v_ref)
        if speed < p.min_speed:
            self._ref = None
            return False
        direction = math.atan2(v_ref[1], v_ref[0])
        if self._ref is None or abs(_angle_diff(direction, self._ref_dir)) > math.radians(45):
            self._ref, self._ref_dir, self._travel = scan, direction, 0.0
            return False
        self._travel += speed * dt
        if self._travel < p.travel:
            return False
        changed, compared = changed_beams(self._ref, scan, p.beam_change)
        self._ref, self._ref_dir, self._travel = scan, direction, 0.0
        if compared < p.min_compared_beams:
            return False
        return changed < p.min_changed_beams


def _angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _valid(r, lo, hi):
    return lo <= r <= hi and math.isfinite(r)


def changed_beams(ref, cur, threshold):
    """(beams whose range changed by more than threshold, beams compared).

    Beams are matched by angle, so the scans may have different beam counts.
    """
    r_min0, r_inc0, r0, lo0, hi0 = ref
    a_min, a_inc, rs, lo, hi = cur
    if r_inc0 == 0 or a_inc == 0 or not r0:
        return 0, 0
    changed = compared = 0
    for i, r in enumerate(rs):
        if not _valid(r, lo, hi):
            continue
        j = _beam_index(a_min + i * a_inc, r_min0, r_inc0, len(r0))
        if j is None or not _valid(r0[j], lo0, hi0):
            continue
        compared += 1
        if abs(r - r0[j]) > threshold:
            changed += 1
    return changed, compared


def _beam_index(angle, angle_min, inc, n):
    """Index of the beam nearest `angle` in a scan, or None if outside it."""
    j = int(round((angle - angle_min) / inc))
    if abs(abs(n * inc) - 2 * math.pi) < abs(inc) * 1.5:  # a full turn wraps around
        return j % n
    return j if 0 <= j < n else None
