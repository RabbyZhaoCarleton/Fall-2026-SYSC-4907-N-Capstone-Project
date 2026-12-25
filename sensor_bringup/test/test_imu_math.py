import math

import pytest

from sensor_bringup.imu_math import YawCounter, gravity_check, yaw_of


@pytest.mark.parametrize('angle', [90, 180, 360, -90, 720])
def test_yaw_counter_counts_whole_turns(angle):
    c = YawCounter()
    for k in range(201):
        half = math.radians(angle) * k / 200 / 2
        c.add(yaw_of(math.cos(half), 0, 0, math.sin(half)))
    assert math.degrees(c.total) == pytest.approx(angle, abs=1e-6)


def test_gravity_check():
    assert gravity_check((0.1, -0.1, 9.7))[:2] == ('+z', True)
    assert gravity_check((-9.9, 0.2, 0.0))[:2] == ('-x', True)
    assert gravity_check((0.0, 3.0, 9.3))[1] is False       # tilted 18 deg
    assert gravity_check((0.0, 0.0, 8.5))[1] is False       # wrong scale
