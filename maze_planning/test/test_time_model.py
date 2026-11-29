"""Driving time estimates."""

import math

from maze_planning.core.time_model import (TimeModel, angle_diff, trapezoid_position,
                                           trapezoid_time)


def test_angle_diff_wraps():
    assert math.isclose(angle_diff(math.radians(170), math.radians(-170)), math.radians(20))
    assert math.isclose(angle_diff(0.0, math.pi), math.pi)


def test_straight_leg_is_distance_over_speed():
    tm = TimeModel(cruise_speed=0.1, acceleration=0.0)
    est = tm.leg([(0, 0), (1, 0)], 0.0, 0.0)
    assert math.isclose(est.distance, 1.0) and math.isclose(est.time, 10.0)


def test_u_turn_costs_rotation_time():
    tm = TimeModel(cruise_speed=0.1, acceleration=0.0, rotate_speed=1.0,
                   angular_acceleration=0.0, turn_overhead=0.5)
    ahead = tm.leg([(0, 0), (1, 0)], 0.0, 0.0)
    behind = tm.leg([(0, 0), (-1, 0)], 0.0, math.pi)  # must turn around first
    assert math.isclose(behind.time - ahead.time, math.pi / 1.0 + 0.5)


def test_gentle_turns_are_free():
    tm = TimeModel(cruise_speed=0.1, acceleration=0.0, inplace_turn_threshold=0.785)
    est = tm.leg([(0, 0), (1, 0), (2, 0.3)], 0.0, math.atan2(0.3, 1.0))
    assert math.isclose(est.time, est.distance / 0.1)


def test_holonomic_ignores_route_corners():
    tm = TimeModel(cruise_speed=0.1, acceleration=0.0, holonomic=True)
    est = tm.leg([(0, 0), (1, 0), (1, 1)], 0.0, 0.0)
    assert math.isclose(est.time, 20.0)


def test_trapezoid_long_and_short_moves():
    # 1 m at 0.3 m/s, 0.5 m/s^2: 0.6 s to speed up + 0.6 s to slow down, which
    # costs v/a = 0.6 s more than cruising the whole way.
    assert math.isclose(trapezoid_time(1.0, 0.3, 0.5), 1.0 / 0.3 + 0.6)
    # 0.1 m is too short to reach 0.3 m/s (needs v^2/a = 0.18 m): triangle profile.
    assert math.isclose(trapezoid_time(0.1, 0.3, 0.5), 2 * math.sqrt(0.1 / 0.5))
    assert trapezoid_time(0.0, 0.3, 0.5) == 0.0


def test_trapezoid_position_matches_time():
    for d in (0.05, 0.18, 1.0, 3.0):
        total = trapezoid_time(d, 0.3, 0.5)
        assert trapezoid_position(0.0, d, 0.3, 0.5) == 0.0
        assert math.isclose(trapezoid_position(total, d, 0.3, 0.5), d)
        assert math.isclose(trapezoid_position(total / 2, d, 0.3, 0.5), d / 2)   # symmetric
        xs = [trapezoid_position(total * k / 50, d, 0.3, 0.5) for k in range(51)]
        assert all(b >= a for a, b in zip(xs, xs[1:]))                         # never backwards


def test_stops_at_sharp_corners_cost_time():
    tm = TimeModel()   # 0.3 m/s, 0.5 m/s^2
    straight = tm.leg([(0, 0), (1, 0)], 0.0, 0.0)
    corner = tm.leg([(0, 0), (0.5, 0), (0.5, 0.5)], 0.0, math.pi / 2)   # same length, one 90 deg turn
    # Two runs (each pays the speed-up/slow-down) plus one in-place turn.
    expected = 2 * trapezoid_time(0.5, 0.3, 0.5) + trapezoid_time(math.pi / 2, 1.5, 2.5) + 0.3
    assert math.isclose(corner.time, expected)
    assert corner.time > straight.time
