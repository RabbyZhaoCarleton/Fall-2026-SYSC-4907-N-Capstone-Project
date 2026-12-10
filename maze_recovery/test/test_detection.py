import math
import random

from maze_recovery.detection import CollisionDetector, StallDetector, changed_beams

DT = 0.005  # 200 Hz IMU


def drive(det, cmd, seconds, t0=0.0, noise=0.017, impact=None, wz=0.0, seed=1):
    """Run the detector with a robot that follows the drive ramp exactly.

    impact: (start, duration, decel) applied along x on top of the ramp.
    Returns (collided times, final time).
    """
    rng = random.Random(seed)
    det.set_command(*cmd)
    hits, t = [], t0
    v = det.v_ref
    while t < t0 + seconds:
        t += DT
        step = det.p.drive_max_accel * DT
        nv = tuple(min(c, o + step) if c > o else max(c, o - step) for o, c in zip(v, cmd[:2]))
        ax = (nv[0] - v[0]) / DT - wz * nv[1]
        ay = (nv[1] - v[1]) / DT + wz * nv[0]
        v = nv
        if impact and impact[0] <= t < impact[0] + impact[1]:
            ax -= impact[2]
        r = det.update(t, ax + rng.gauss(0, noise), ay + rng.gauss(0, noise), wz)
        if r.collided:
            hits.append(t)
    return hits, t


def test_steady_driving_is_not_a_collision():
    det = CollisionDetector()
    hits, _ = drive(det, (0.25, 0.0, 0.0), 30.0)
    assert hits == []


def test_ramping_up_and_stopping_is_not_a_collision():
    det = CollisionDetector()
    hits, t = drive(det, (0.3, 0.0, 0.0), 3.0)
    hits2, _ = drive(det, (0.0, 0.0, 0.0), 3.0, t0=t)
    assert hits == [] and hits2 == []


def test_turning_while_driving_is_not_a_collision():
    det = CollisionDetector()
    hits, _ = drive(det, (0.2, 0.0, 1.0), 10.0, wz=1.0)
    assert hits == []


def test_bump_at_speed_is_detected():
    det = CollisionDetector()
    hits, _ = drive(det, (0.2, 0.0, 0.0), 2.0, impact=(1.5, 0.02, 0.2 / 0.02))
    assert hits and 1.5 <= hits[0] < 1.56


def test_bump_while_reversing_is_detected():
    det = CollisionDetector()
    # moving backwards: the impact pushes forwards (+x), i.e. decelerates the motion
    hits, _ = drive(det, (-0.1, 0.0, 0.0), 2.0, impact=(1.5, 0.02, -0.1 / 0.01))
    assert hits


def test_standing_still_is_never_judged():
    det = CollisionDetector()
    hits, _ = drive(det, (0.0, 0.0, 0.0), 2.0, impact=(1.0, 0.02, 20.0))
    assert hits == []


def test_bias_is_learned_while_still():
    det = CollisionDetector()
    det.set_command(0.0, 0.0, 0.0)
    t = 0.0
    for _ in range(2000):
        t += DT
        det.update(t, 0.4, -0.2, 0.0)
    assert abs(det.bias[0] - 0.4) < 0.01 and abs(det.bias[1] + 0.2) < 0.01


def scan(ranges):
    n = len(ranges)
    return (0.0, 2 * math.pi / n, list(ranges), 0.12, 3.5)


def corridor_scan(x, noise=0.0, seed=0):
    """360 beams from a robot at x in a 0.5 m corridor running from x = -2 to 1.

    The side walls are parallel to the motion, so their beams never change;
    only the end walls tell that the robot moved.
    """
    rng = random.Random(seed)
    rs = []
    for i in range(360):
        a = math.radians(i)
        c, s = math.cos(a), math.sin(a)
        cands = []
        if c > 1e-6:
            cands.append((1.0 - x) / c)
        if c < -1e-6:
            cands.append((x + 2.0) / -c)
        if abs(s) > 1e-6:
            cands.append(0.25 / abs(s))
        r = min(cands)
        rs.append(r + rng.gauss(0, noise) if r <= 3.5 else math.inf)
    return scan(rs)


def test_stall_when_ranges_do_not_change():
    st = StallDetector()
    hits = [st.update(0.2 * k, corridor_scan(0.0, 0.01, seed=k), (0.1, 0.0)) for k in range(10)]
    assert any(hits)


def test_no_stall_when_moving_along_a_corridor():
    st = StallDetector()
    hits = [st.update(0.2 * k, corridor_scan(-1.0 + 0.02 * k, 0.01, seed=k), (0.1, 0.0))
            for k in range(40)]
    assert not any(hits)


def test_no_stall_without_a_command():
    st = StallDetector()
    hits = [st.update(0.2 * k, corridor_scan(0.0), (0.0, 0.0)) for k in range(30)]
    assert not any(hits)


def test_noise_alone_changes_few_beams():
    changed, compared = changed_beams(corridor_scan(0.0, 0.01, 1), corridor_scan(0.0, 0.01, 2), 0.04)
    assert compared > 300 and changed < 5


def test_moving_changes_the_end_wall_beams():
    changed, _ = changed_beams(corridor_scan(0.0), corridor_scan(0.08), 0.04)
    assert changed >= 10
