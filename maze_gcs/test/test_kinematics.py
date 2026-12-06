"""Mecanum kinematics: inverse and forward must undo each other."""

import itertools

import pytest

from maze_gcs.kinematics import MecanumGeometry, body_to_wheels, wheels_to_body

G = MecanumGeometry(0.040, 0.075, 0.10)


@pytest.mark.parametrize('vx,vy,wz', list(itertools.product([-0.3, 0.0, 0.3], [-0.2, 0.0, 0.2],
                                                              [-1.0, 0.0, 1.0])))
def test_round_trip(vx, vy, wz):
    back = wheels_to_body(body_to_wheels(vx, vy, wz, G), G)
    assert back == pytest.approx((vx, vy, wz), abs=1e-9)


def test_forward_all_wheels_same_direction():
    w = body_to_wheels(0.3, 0.0, 0.0, G)
    assert all(x == pytest.approx(0.3 / 0.04) for x in w)


def test_strafe_left_pattern():
    fl, fr, rl, rr = body_to_wheels(0.0, 0.2, 0.0, G)
    assert fl < 0 and fr > 0 and rl > 0 and rr < 0


def test_turn_left_pattern():
    fl, fr, rl, rr = body_to_wheels(0.0, 0.0, 1.0, G)
    assert fl < 0 and fr > 0 and rl < 0 and rr > 0
