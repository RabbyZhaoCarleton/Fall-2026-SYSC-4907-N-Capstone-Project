"""How long a drive takes.

The goal is the most *time*-efficient plan, not just the shortest. Driving time
is more than distance / speed:

* The robot stops and turns in place at sharp corners. With Nav2's rotation shim
  controller (nav2_maze.yaml: angular_dist_threshold 0.785 rad), any heading
  change over ~45 degrees is done as an in-place rotation.
* Every stop costs time: the robot has to slow down before it and speed up
  again after it. In a maze of 0.5 m cells the straight runs are short, so at
  0.3 m/s this is a real share of the driving time.
* After a pickup the robot faces the object; after a drop-off it faces the exit.
  Leaving usually means turning around first.

So a leg is cut into straight *runs* between stops (sharp corners), and

    time = sum over runs  (trapezoid time of the run: speed up, cruise, slow down)
         + sum over sharp turns (trapezoid time of the rotation + turn_overhead)

    trapezoid time of a distance d at top speed v and acceleration a:
        d >= v^2 / a:  d / v + v / a          (reaches v, cruises, brakes)
        d <  v^2 / a:  2 * sqrt(d / a)        (too short to reach v)

Gentle heading changes (under inplace_turn_threshold) are taken while driving:
no stop, no extra time.

With a holonomic (mecanum) drive the robot can strafe, so it does not need to
face the direction it drives in; then it does not rotate at corners (it still
stops to change direction), and only the change between the start and goal
headings is turned.

All of these are parameters (config/global_planner.yaml). Tune them by comparing
the planner's estimates with the measured step times that the task manager logs.
"""

import math
from dataclasses import dataclass

from .search import polyline_length


def angle_diff(a, b):
    """Smallest signed angle from a to b, in (-pi, pi]."""
    d = (b - a) % (2.0 * math.pi)
    if d > math.pi:
        d -= 2.0 * math.pi
    return d


def trapezoid_time(distance, top_speed, acceleration):
    """Time to cover `distance` from rest to rest: speed up, cruise, slow down.

    Works the same for straight lines (m, m/s, m/s^2) and rotations (rad, rad/s,
    rad/s^2). acceleration <= 0 or infinite means "instant" (distance / speed).
    """
    distance = abs(distance)
    if distance == 0.0:
        return 0.0
    if acceleration <= 0.0 or math.isinf(acceleration):
        return distance / top_speed
    if distance >= top_speed * top_speed / acceleration:
        return distance / top_speed + top_speed / acceleration
    return 2.0 * math.sqrt(distance / acceleration)


def trapezoid_position(t, distance, top_speed, acceleration):
    """How far along a rest-to-rest move of `distance` the robot is at time t.

    The inverse of trapezoid_time, used by the lightweight simulator to move the
    fake robot the way the planner expects it to move.
    """
    total = trapezoid_time(distance, top_speed, acceleration)
    if t >= total:
        return distance
    if acceleration <= 0.0 or math.isinf(acceleration):
        return top_speed * t
    # Peak speed: top_speed, or lower if the move is too short to reach it.
    peak = min(top_speed, math.sqrt(distance * acceleration))
    t_acc = peak / acceleration
    if t < t_acc:                       # speeding up
        return 0.5 * acceleration * t * t
    d_acc = 0.5 * peak * t_acc
    t_cruise = total - 2.0 * t_acc
    if t < t_acc + t_cruise:            # cruising
        return d_acc + peak * (t - t_acc)
    left = total - t                    # slowing down (mirror of speeding up)
    return distance - 0.5 * acceleration * left * left


@dataclass
class LegEstimate:
    distance: float      # m driven
    time: float          # s
    turning: float       # rad turned in place in total (for reports)


@dataclass
class TimeModel:
    # Driving. 0.3 m/s cruise (team's choice for the mecanum chassis). The
    # acceleration is an assumption to be measured: 0.5 m/s^2 reaches 0.3 m/s
    # in 0.6 s over 9 cm, gentle enough to limit mecanum roller slip.
    cruise_speed: float = 0.3           # m/s top speed on straight runs
    acceleration: float = 0.5           # m/s^2, speeding up and slowing down
    # Turning in place. For a mecanum base, omega = wheel speed / (lx + ly), with
    # lx, ly half the wheelbase and half the track. Assuming lx + ly = 0.2 m
    # (wheels about 20 cm apart both ways) and wheels at 0.3 m/s: 1.5 rad/s.
    rotate_speed: float = 1.5           # rad/s top in-place turning speed
    angular_acceleration: float = 2.5   # rad/s^2 (= 0.5 m/s^2 / 0.2 m)
    inplace_turn_threshold: float = 0.785  # rad; sharper turns are done in place
    turn_overhead: float = 0.3          # s lost per in-place turn (settling)
    goal_yaw_tolerance: float = 0.25    # rad; Nav2's yaw_goal_tolerance
    holonomic: bool = False             # True for a mecanum drive that strafes
    pick_time: float = 20.0             # s to pick up one object (align, grasp, lift, check)
    place_time: float = 8.0             # s to drop one object into a bin

    def run_time(self, distance):
        """Straight run from rest to rest."""
        return trapezoid_time(distance, self.cruise_speed, self.acceleration)

    def turn_time(self, angle):
        """In-place rotation from rest to rest, including settling."""
        if abs(angle) < 1e-9:
            return 0.0
        return (trapezoid_time(angle, self.rotate_speed, self.angular_acceleration)
                + self.turn_overhead)

    def leg(self, points, start_yaw, goal_yaw):
        """Estimate driving along points (list of (x, y)) from start_yaw, ending at goal_yaw."""
        distance = polyline_length(points)

        # Straight segments with a length and a heading.
        segments = []
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            length = math.hypot(x1 - x0, y1 - y0)
            if length > 1e-6:
                segments.append((length, math.atan2(y1 - y0, x1 - x0)))

        time, turning = 0.0, 0.0
        run = 0.0                 # length of the current straight run
        heading = start_yaw       # where the robot faces (non-holonomic)
        for k, (length, seg_heading) in enumerate(segments):
            # Turn needed to drive this segment: from the robot's heading (first
            # segment) or from the previous segment's direction.
            prev = start_yaw if k == 0 else segments[k - 1][1]
            if self.holonomic:
                sharp = k > 0 and abs(angle_diff(prev, seg_heading)) >= self.inplace_turn_threshold
                if sharp:               # stop to change direction, no rotation
                    time += self.run_time(run)
                    run = 0.0
            else:
                turn = angle_diff(prev, seg_heading)
                if abs(turn) >= self.inplace_turn_threshold:
                    time += self.run_time(run)      # stop at the corner
                    run = 0.0
                    time += self.turn_time(turn)    # rotate in place
                    turning += abs(turn)
                heading = seg_heading
            run += length
        time += self.run_time(run)                  # last run, stopping at the goal

        # Face the goal heading (Nav2's goal checker needs it within tolerance).
        final = angle_diff(start_yaw if self.holonomic else heading, goal_yaw)
        if abs(final) > self.goal_yaw_tolerance:
            time += self.turn_time(final)
            turning += abs(final)
        return LegEstimate(distance, time, turning)
