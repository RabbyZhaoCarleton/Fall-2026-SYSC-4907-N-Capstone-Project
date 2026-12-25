import math
import random

import pytest

from esp32_bridge import protocol
from esp32_bridge.odometry import ClockSync, MecanumOdometry, wrap_diff

R, HALF, CPR = 0.04, 0.1515, 1100.0


def test_frame_and_parse_round_trip():
    assert protocol.parse(protocol.frame('E,20,1,-2,3,4')) == ('E', ['20', '1', '-2', '3', '4'])


@pytest.mark.parametrize('line', [b'', b'\n', b'$V,1*', b'V,1,2,3*00', b'$V,1,2,3*ZZ',
                                  b'ets Jul 29 2019 12:21:46\r\n', b'\xff\xfe$*'])
def test_damaged_lines_are_dropped(line):
    assert protocol.parse(line) is None


def test_every_single_character_error_is_caught():
    good = protocol.frame('V,0.3000,0.0000,-1.5000')
    for i in range(1, len(good) - 1):
        bad = bytearray(good)
        bad[i] ^= 0x01
        assert protocol.parse(bytes(bad)) is None


def test_wrap_diff():
    assert wrap_diff(-2**31 + 5, 2**31 - 5) == 10
    assert wrap_diff(3, 10) == -7


def drive(vx, vy, wz, seconds, dt=0.02, start=0):
    """Exact counts for a constant body velocity (same formulas as mecanum.h)."""
    turn = HALF * wz
    w = [(vx - vy - turn) / R, (vx + vy + turn) / R, (vx + vy - turn) / R, (vx - vy + turn) / R]
    od = MecanumOdometry(R, HALF, CPR)
    for k in range(int(seconds / dt) + 1):
        od.update(round(k * dt * 1000),
                  [start + round(wi * k * dt / (2 * math.pi) * CPR) for wi in w])
    return od


@pytest.mark.parametrize('v, pose', [
    ((0.3, 0, 0), (0.6, 0, 0)), ((0, 0.2, 0), (0, 0.4, 0)), ((0, 0, 1.0), (0, 0, 2.0)),
    # a quarter circle of radius 0.3 m
    ((0.3 * math.pi / 4, 0, math.pi / 4), (0.3, 0.3, math.pi / 2)),
])
def test_odometry_follows_the_motion(v, pose):
    od = drive(*v, 2.0)
    assert (od.x, od.y, od.yaw) == pytest.approx(pose, abs=0.004)
    assert (od.vx, od.vy, od.wz) == pytest.approx(v, abs=0.03)


def test_counter_wrap_and_restart_make_no_jump():
    od = MecanumOdometry(R, HALF, CPR)
    top = 2**31 - 10
    od.update(0, [top] * 4)
    od.update(20, [top + 20 - 2**32] * 4)
    x = od.x
    assert x == pytest.approx(20 / CPR * 2 * math.pi * R)
    assert not od.update(5, [0] * 4)          # the ESP32 restarted
    od.update(25, [0] * 4)
    assert od.x == x


def test_clock_sync_removes_jitter_and_survives_a_restart():
    random.seed(1)
    sync, errors = ClockSync(), []
    for k in range(3000):
        true = 1000.0 + k * 0.02
        t = sync.to_local(int(k * 20) + 500, true + 0.001 + random.random() * 0.015)
        errors.append(abs(t - true))
    assert max(errors[200:]) < 0.004
    assert sync.to_local(10, 2000.0) == 2000.0
