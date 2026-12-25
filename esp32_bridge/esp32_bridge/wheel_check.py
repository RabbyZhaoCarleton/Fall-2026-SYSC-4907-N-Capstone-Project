"""wheel_check: measure the values in config/esp32_bridge.yaml that are only guesses.

Talks to the ESP32 directly, so stop the bridge first.

    ros2 run esp32_bridge wheel_check --cpr          turn a wheel by hand: counts_per_rev
    ros2 run esp32_bridge wheel_check                spin each wheel: encoder_signs, full_speed

PUT THE ROBOT ON BLOCKS, wheels off the ground, before the second one.
"""

import argparse
import math
import sys
import time

from . import protocol
from .link import SerialLink

NAMES = ['front left', 'front right', 'rear left', 'rear right']


def read_counts(link, seconds, keep_alive=None):
    """Collect (ms, counts) for a while; repeats the keep_alive message meanwhile."""
    out, end, last = [], time.monotonic() + seconds, 0.0
    while time.monotonic() < end:
        if keep_alive and time.monotonic() - last > 0.1:
            link.send(keep_alive)
            last = time.monotonic()
        for kind, f in link.receive():
            if kind == 'E':
                out.append((int(f[0]), [int(c) for c in f[1:]]))
    if not out:
        sys.exit('No encoder messages. Is robot_firmware on the ESP32, and is the port right?')
    return out


def measure_cpr(link, turns):
    start = read_counts(link, 0.3)[-1][1]
    input(f'Turn ONE wheel exactly {turns} full turns by hand, then press Enter. ')
    end = read_counts(link, 0.3)[-1][1]
    moved = [abs(b - a) for a, b in zip(start, end)]
    i = moved.index(max(moved))
    if moved[i] < 50:
        sys.exit('No wheel moved. Check that the encoder has power (3.3 V) and is plugged in.')
    print(f'\nThe {NAMES[i]} wheel: {moved[i]} counts\n\ncounts_per_rev: {moved[i] / turns:.1f}')


def wheel_speed(link, wheel, throttle, cpr):
    """Average speed (rad/s, signed) of a wheel at a fixed throttle, once it is up to speed."""
    run = read_counts(link, 1.5, f'M,{wheel},{throttle:.2f}')
    settled = [r for r in run if r[0] > run[0][0] + 700]
    (t0, a), (t1, b) = settled[0], settled[-1]
    link.send(f'M,{wheel},0')
    read_counts(link, 0.5)
    return (b[wheel] - a[wheel]) / cpr * 2.0 * math.pi / ((t1 - t0) / 1000.0)


def check_wheels(link, cpr, ask):
    signs, full = [], []
    for i, name in enumerate(NAMES):
        speeds = [wheel_speed(link, i, t, cpr) / t for t in (0.3, 0.5)]
        if ask and input(f'Did the {name.upper()} wheel (and only that one) roll FORWARD? [y/n] ') \
                .strip().lower() != 'y':
            sys.exit('Fix the wiring, or MOTOR_PIN / MOTOR_INVERT in config.h, then run this again.')
        mean = sum(speeds) / len(speeds)
        if abs(mean) < 0.5:
            sys.exit(f'The {name} encoder counts nothing. Check its wiring.')
        signs.append(1 if mean > 0 else -1)
        full.append(abs(mean))
        print(f'  {name:<12} {abs(mean):5.1f} rad/s at full throttle, '
              f'encoder {"normal" if mean > 0 else "reversed"}')
    # The slowest wheel sets the limit, so that no wheel is asked for more than it can do.
    print(f'\nencoder_signs: {signs}\nfull_speed: {min(full):.1f}')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/esp32')
    ap.add_argument('--cpr', action='store_true', help='measure counts_per_rev by hand')
    ap.add_argument('--turns', type=int, default=5, help='turns to make with --cpr')
    ap.add_argument('--counts-per-rev', type=float, default=1100.0,
                    help='the value measured with --cpr')
    ap.add_argument('--yes', action='store_true', help='skip the questions')
    a = ap.parse_args()
    link = SerialLink(a.port)
    # Known settings: all signs +1, so the raw counting direction shows.
    link.send(protocol.settings(0.04, 0.15, a.counts_per_rev, 15.0, 0.03, 0.15, 1.0, 6.0, [1] * 4))
    try:
        if a.cpr:
            measure_cpr(link, a.turns)
        else:
            if not a.yes and input('Are all four wheels off the ground? [y/n] ') \
                    .strip().lower() != 'y':
                sys.exit('Put the robot on blocks first.')
            check_wheels(link, a.counts_per_rev, not a.yes)
        print('\nCopy this into esp32_bridge/config/esp32_bridge.yaml.')
    finally:
        link.send(protocol.velocity(0, 0, 0))
        link.close()


if __name__ == '__main__':
    main()
