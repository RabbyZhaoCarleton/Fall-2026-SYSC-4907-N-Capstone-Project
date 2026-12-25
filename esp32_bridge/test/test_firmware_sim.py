"""Runs the real firmware (arduino/robot_firmware) on this PC against its simulated chassis."""

import math
import os
import shutil
import signal
import subprocess
import time

import pytest

from esp32_bridge import protocol
from esp32_bridge.odometry import MecanumOdometry

pytest.importorskip('serial')
from esp32_bridge.link import SerialLink  # noqa: E402

BUILD = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                     '../../arduino/robot_firmware/host_sim/build.sh')
pytestmark = pytest.mark.skipif(not os.path.exists(BUILD) or not shutil.which('g++'),
                                reason='needs the arduino folder and g++')
R, HALF, CPR = 0.04, 0.1515, 1100.0


def settings(signs=(1, 1, 1, 1)):
    return protocol.settings(R, HALF, CPR, 15.0, 0.03, 0.15, 1.0, 6.0, signs)


@pytest.fixture(scope='module')
def binary(tmp_path_factory):
    out = str(tmp_path_factory.mktemp('sim') / 'robot_sim')
    subprocess.run([BUILD, out], check=True)
    return out


class Robot:
    def __init__(self, binary, port, *args):
        self.proc = subprocess.Popen([binary, '--link', port, *args], stdout=subprocess.PIPE)
        self.proc.stdout.readline()
        self.link = SerialLink(port)
        self.odom = MecanumOdometry(R, HALF, CPR)
        self.status, self.seen = None, []
        self.link.send(settings())

    def run(self, seconds, body=None):
        """Let it run, repeating body (a command) at 20 Hz."""
        end, last = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            if body and time.monotonic() - last > 0.05:
                self.link.send(body)
                last = time.monotonic()
            for kind, f in self.link.receive():
                self.seen.append(kind)
                if kind == 'E':
                    self.odom.update(int(f[0]), [int(c) for c in f[1:]])
                elif kind == 'S':
                    self.status = int(f[1])

    def close(self):
        self.link.close()
        self.proc.terminate()
        self.proc.wait()


@pytest.fixture
def robot(binary, tmp_path):
    made = []

    def make(*args):
        made.append(Robot(binary, str(tmp_path / 'esp32'), *args))
        return made[-1]
    yield make
    for r in made:
        r.close()


def flag(name):
    return next(bit for bit, n in protocol.FLAGS.items() if n == name)


@pytest.mark.parametrize('v', [(0.3, 0, 0), (-0.2, 0, 0), (0, 0.2, 0), (0, 0, 1.5), (0.15, 0.1, 0.5)])
def test_reaches_the_commanded_velocity(robot, v):
    """Although the four simulated motors all differ from the configured full_speed."""
    r = robot()
    r.run(1.5, protocol.velocity(*v))
    speeds = []
    for _ in range(25):
        r.run(0.02, protocol.velocity(*v))
        speeds.append((r.odom.vx, r.odom.vy, r.odom.wz))
    mean = [sum(s[k] for s in speeds) / len(speeds) for k in range(3)]
    assert mean == pytest.approx(v, abs=0.02)
    assert not r.status & ~flag('COMMAND_TIMEOUT')


def test_stops_when_commands_stop(robot):
    r = robot()
    r.run(1.0, protocol.velocity(0.3, 0, 0))
    r.run(1.2)
    assert r.status & flag('COMMAND_TIMEOUT')
    x = r.odom.x
    r.run(0.5)
    assert r.odom.x == pytest.approx(x, abs=0.001)


def test_estop_stops_quickly_and_does_not_restart_by_itself(robot):
    r = robot()
    r.run(1.0, protocol.velocity(0.3, 0, 0))
    os.kill(r.proc.pid, signal.SIGUSR1)
    x = r.odom.x
    r.run(0.5, protocol.velocity(0.3, 0, 0))       # proposal 4.6: halted within 0.5 s
    assert r.odom.vx == pytest.approx(0, abs=0.01)
    assert r.odom.x - x < 0.06
    assert r.status & flag('ESTOP')
    os.kill(r.proc.pid, signal.SIGUSR1)
    x = r.odom.x
    r.run(0.5)
    assert r.odom.x == pytest.approx(x, abs=0.002)


def test_reversed_encoder_is_caught_before_the_wheel_runs_away(robot):
    r = robot('--reverse-encoder', '2')
    r.run(1.5, protocol.velocity(0.3, 0, 0))
    assert r.status & flag('ENCODER_REVERSED')
    assert max(abs(w) for w in r.odom.wheel_speed) < 0.1
    # telling the firmware about it (encoder_signs) fixes it
    r.link.send(settings((1, 1, -1, 1)))
    r.run(1.5, protocol.velocity(0.3, 0, 0))
    assert not r.status & flag('ENCODER_REVERSED')
    assert r.odom.vx == pytest.approx(0.3, abs=0.03)


def test_dead_encoder_is_reported_and_speed_stays_bounded(robot):
    r = robot('--dead-encoder', '1')
    r.link.send('D,1')
    r.run(3.0, protocol.velocity(0.2, 0, 0))
    assert r.status & flag('WHEEL_STALLED')
    throttle = []
    end = time.monotonic() + 0.5
    while time.monotonic() < end:
        r.link.send(protocol.velocity(0.2, 0, 0))
        throttle += [float(f[-3]) for k, f in r.link.receive() if k == 'T']
    assert 0 < max(throttle) <= 0.2 / R / 15.0 + 0.36


def imu_samples(robot, seconds, body=None):
    out, end, last = [], time.monotonic() + seconds, 0.0
    while time.monotonic() < end:
        if body and time.monotonic() - last > 0.05:
            robot.link.send(body)
            last = time.monotonic()
        out += [[int(x) for x in f] for k, f in robot.link.receive() if k == 'I']
    return out


def test_imu_measures_turning_and_gravity(robot):
    r = robot()
    r.run(1.5)
    s = imu_samples(r, 1.0)
    assert 90 <= len(s) <= 105                                  # 100 Hz
    assert sum(x[6] for x in s) / len(s) / 100 == pytest.approx(9.81, abs=0.05)
    r.run(1.0, protocol.velocity(0, 0, 1.0))
    s = imu_samples(r, 0.5, protocol.velocity(0, 0, 1.0))
    assert sum(x[3] for x in s) / len(s) / 900 == pytest.approx(1.0, abs=0.05)
    assert not r.status & flag('IMU_MISSING')


def test_missing_imu_is_reported_and_the_wheels_still_work(robot):
    r = robot('--imu', '0')
    r.run(1.5, protocol.velocity(0.2, 0, 0))
    assert r.status & flag('IMU_MISSING')
    assert r.odom.vx == pytest.approx(0.2, abs=0.03)


def test_imu_recovers_after_bus_errors(robot):
    r = robot()
    r.run(1.5)
    os.kill(r.proc.pid, signal.SIGUSR2)
    r.run(0.5)
    assert r.status & flag('IMU_MISSING')
    r.run(1.5)
    assert not r.status & flag('IMU_MISSING')
    assert imu_samples(r, 0.3)


def test_imu_calibration_can_be_read_and_restored(robot):
    r = robot()
    r.run(1.2)
    data = ''.join(f'{i:02X}' for i in range(10, 32))
    r.link.send(f'L,{data}')
    r.run(0.3)
    r.link.send('K')
    end, got = time.monotonic() + 1.0, None
    while time.monotonic() < end and got is None:
        got = next((f[0] for k, f in r.link.receive() if k == 'K'), None)
    assert got == data
    assert imu_samples(r, 0.3)                                  # and it runs again


def test_damaged_and_silly_messages_are_ignored(robot):
    r = robot()
    good = protocol.frame('V,0.3,0,0')
    for bad in (good.replace(b'0.3', b'0.9'), b'$V,nan,0,0*', b'x' * 500 + b'\n',
                protocol.frame('V,nan,0,0'), protocol.frame('V,1'), protocol.frame('M,7,1'),
                protocol.frame('G,0,0,0,0,0,0,0,0,1,1,1,1')):
        r.link._ser.write(bad)
    r.run(1.5)                                      # also long enough for the IMU to start
    assert r.odom.x == 0 and math.isclose(r.odom.yaw, 0)
    assert r.status == flag('COMMAND_TIMEOUT')      # still configured, never commanded
