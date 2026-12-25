"""imu_test: the IMU tests from proposal 4.1.4, with a pass / fail for each.

    ros2 run sensor_bringup imu_test --still          noise and drift, robot at rest
    ros2 run sensor_bringup imu_test --turn 90        4.1.4 a, b: turn it by hand, compare
    ros2 run sensor_bringup imu_test --gravity        4.1.4 c: gravity on one axis at a time

Every result is also added to ~/sensor_logs/imu_test.csv, for the report.
"""

import argparse
import csv
import math
import os
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .imu_math import YawCounter, gravity_check, mean, stddev, yaw_of

LOG = os.path.expanduser('~/sensor_logs/imu_test.csv')


class Reader:
    def __init__(self, node, topic):
        self.node, self.samples = node, []
        node.create_subscription(Imu, topic, self.samples.append, qos_profile_sensor_data)

    def collect(self, seconds):
        self.samples.clear()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if len(self.samples) < 10:
            raise SystemExit('No data on the IMU topic. Is the bridge running?')
        return list(self.samples)


def log(test, truth, measured, error, ok):
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    new = not os.path.exists(LOG)
    with open(LOG, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['time', 'test', 'expected', 'measured', 'error', 'passed'])
        w.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), test, truth, measured, error, ok])


def verdict(ok):
    return 'PASS' if ok else 'FAIL'


def test_still(reader, seconds):
    print(f'Leave the robot still for {seconds:.0f} s...')
    s = reader.collect(seconds)
    gyro = [[getattr(m.angular_velocity, a) for m in s] for a in 'xyz']
    accel = [[getattr(m.linear_acceleration, a) for m in s] for a in 'xyz']
    yaw = YawCounter()
    for m in s:
        yaw.add(yaw_of(m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z))
    drift = math.degrees(yaw.total) / seconds * 60
    print(f'  rate            {len(s) / seconds:6.1f} Hz')
    print('  gyro average    ' + ' '.join(f'{mean(g):+.4f}' for g in gyro) + ' rad/s (should be 0)')
    print(f'  heading drift   {drift:+6.2f} deg/min')
    print('\nFor esp32_bridge.yaml:')
    print(f'  stddev_imu_gyro: {max(stddev(g) for g in gyro):.4f}')
    print(f'  stddev_imu_accel: {max(stddev(a) for a in accel):.4f}')
    ok = max(abs(mean(g)) for g in gyro) < 0.01
    print(verdict(ok))
    log('still, deg/min', 0, f'{drift:.2f}', f'{drift:.2f}', ok)
    return ok


def test_turn(reader, angle, tolerance):
    print(f'Mark where the robot points. Turn it {angle:.0f} deg to the LEFT (counter-clockwise, '
          'negative = right) by hand, with a protractor.')
    reader.collect(0.5)
    input('Press Enter, turn it, wait until it is still, then press Enter again. ')
    # Read in the background while waiting for the second Enter.
    import threading
    done = threading.Event()
    threading.Thread(target=lambda: (input(), done.set()), daemon=True).start()
    counter = YawCounter()
    reader.samples.clear()
    while not done.is_set():
        rclpy.spin_once(reader.node, timeout_sec=0.05)
        for m in reader.samples:
            o = m.orientation
            counter.add(yaw_of(o.w, o.x, o.y, o.z))
        reader.samples.clear()
    measured = math.degrees(counter.total)
    error = measured - angle
    ok = abs(error) <= tolerance
    print(f'IMU: {measured:.1f} deg, expected {angle:.1f}, error {error:+.1f} deg   {verdict(ok)}')
    if measured * angle < 0:
        print('The sign is wrong: the board is mounted upside down. Turn imu_joint in '
              'maze_description to match.')
    log('turn, deg', angle, f'{measured:.1f}', f'{error:.1f}', ok)
    return ok


def test_gravity(reader):
    print('Hold the board still in 6 positions, one after the other, so that each of its axes\n'
          'points up and down once. Press Enter for each, or q to stop.')
    seen, all_ok = set(), True
    while len(seen) < 6 and input(f'\n{len(seen)}/6 done. Ready? ').strip().lower() != 'q':
        s = reader.collect(1.0)
        a = [mean([getattr(m.linear_acceleration, k) for m in s]) for k in 'xyz']
        axis, ok, text = gravity_check(a)
        print(f'  {text}   {verdict(ok)}')
        log(f'gravity {axis}, m/s^2', 9.81, f'{max(map(abs, a)):.2f}',
            f'{max(map(abs, a)) - 9.81:.2f}', ok)
        if ok:
            seen.add(axis)
        else:
            all_ok = False
            print('  Hold it straighter and try again. If it stays wrong, run imu_calibrate.')
    return all_ok and len(seen) == 6


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--topic', default='/imu')
    ap.add_argument('--still', action='store_true')
    ap.add_argument('--seconds', type=float, default=20.0, help='how long for --still')
    ap.add_argument('--turn', type=float, metavar='DEG')
    ap.add_argument('--tolerance', type=float, default=3.0, help='allowed error for --turn, deg')
    ap.add_argument('--gravity', action='store_true')
    a = ap.parse_args()
    if not (a.still or a.gravity or a.turn is not None):
        ap.error('choose --still, --turn DEG or --gravity')
    rclpy.init()
    node = rclpy.create_node('imu_test')
    reader = Reader(node, a.topic)
    ok = True
    try:
        if a.still:
            ok &= test_still(reader, a.seconds)
        if a.turn is not None:
            ok &= test_turn(reader, a.turn, a.tolerance)
        if a.gravity:
            ok &= test_gravity(reader)
    except KeyboardInterrupt:
        ok = False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
