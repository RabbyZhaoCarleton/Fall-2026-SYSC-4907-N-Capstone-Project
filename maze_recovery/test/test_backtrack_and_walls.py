import math

from maze_recovery.backtrack import (PathFollower, PathHistory, WallDistances, is_centred,
                                     near_cell_centre, obstacle_ahead, wall_distances)
from maze_recovery.virtual_walls import GridParams, contact_point, segment_points, wall_segment


def test_history_keeps_one_point_per_spacing():
    h = PathHistory(0.02)
    for i in range(101):
        h.add(i * 0.005, 0.0)
    assert len(h.points) == 26
    back = h.backtrack(0.1)
    assert back[0] == h.points[-1] and len(back) == 6


def simulate(follower, pose, steps=400, dt=0.05):
    x, y, yaw = pose
    for _ in range(steps):
        v, w, done = follower.step(x, y, yaw)
        if done:
            return (x, y, yaw), True
        yaw += w * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
    return (x, y, yaw), False


def test_reversing_retraces_an_l_shaped_path():
    h = PathHistory(0.02)
    pts = [(0.0, -0.5 + i * 0.01) for i in range(51)] + [(i * 0.01, 0.0) for i in range(1, 51)]
    for p in pts:
        h.add(*p)
    f = PathFollower(h.backtrack(2.0), reverse=True)
    (x, y, _), done = simulate(f, (0.5, 0.0, 0.0))
    assert done
    assert math.hypot(x - 0.0, y + 0.5) < 0.05


def test_reversing_starts_by_driving_backwards():
    f = PathFollower([(0.5, 0.0), (0.3, 0.0), (0.1, 0.0)], reverse=True)
    v, w, done = f.step(0.5, 0.0, 0.0)
    assert v < 0 and abs(w) < 1e-6 and not done


def test_forward_mode_after_a_bump_while_reversing():
    f = PathFollower([(0.0, 0.0), (0.2, 0.0), (0.4, 0.0)], reverse=False)
    v, w, _ = f.step(0.0, 0.0, 0.0)
    assert v > 0


def test_centred_needs_two_opposite_walls_at_equal_distance():
    assert is_centred(WallDistances(front=2.0, back=1.5, left=0.25, right=0.26), 0.4, 0.03)
    assert not is_centred(WallDistances(front=2.0, back=1.5, left=0.15, right=0.35), 0.4, 0.03)
    assert not is_centred(WallDistances(front=2.0, back=1.5, left=0.25, right=None), 0.4, 0.03)
    # in a cell with walls all round, both pairs must balance
    assert not is_centred(WallDistances(front=0.1, back=0.4, left=0.25, right=0.25), 0.45, 0.03)


def test_wall_distances_from_points():
    pts = [(1.0, 0.0), (-0.3, 0.01), (0.0, 0.25), (0.02, -0.24), (0.5, 0.5)]
    d = wall_distances(pts, 0.1, 0.115)
    assert (d.front, d.back, d.left, d.right) == (1.0, 0.3, 0.25, 0.24)


def test_obstacle_ahead():
    assert obstacle_ahead([(0.12, 0.05)], (1.0, 0.0), 0.10, 0.115)
    assert not obstacle_ahead([(0.40, 0.0)], (1.0, 0.0), 0.10, 0.115)  # low wall: lidar sees past
    assert obstacle_ahead([(0.11, 0.12)], (1.0, 0.0), 0.10, 0.115)     # scraping a wall end


def test_contact_point_is_the_leading_edge():
    cx, cy, heading = contact_point(1.0, 2.0, math.pi / 2, (1.0, 0.0), 0.10, 0.115)
    assert abs(cx - 1.0) < 1e-9 and abs(cy - 2.1) < 1e-9 and abs(heading - math.pi / 2) < 1e-9
    cx, cy, _ = contact_point(0.0, 0.0, 0.0, (-1.0, 0.0), 0.10, 0.115)
    assert abs(cx + 0.10) < 1e-9


def test_wall_snaps_to_the_cell_edge_and_spans_the_lane():
    grid = GridParams()
    seg = wall_segment(0.72, 0.03, 0.05, 0.5, grid)
    assert seg == ((0.75, -0.25), (0.75, 0.25))
    seg = wall_segment(0.1, -0.27, -math.pi / 2, 0.5, grid)  # moving -y
    (x1, y1), (x2, y2) = seg
    assert abs(y1 + 0.25) < 1e-9 and abs(y2 + 0.25) < 1e-9 and abs(x1 + 0.25) < 1e-9 and abs(x2 - 0.25) < 1e-9


def test_wall_in_the_middle_of_a_cell_stays_at_the_contact():
    seg = wall_segment(1.0, 0.0, 0.0, 0.5, GridParams())
    assert seg[0][0] == 1.0


def test_unsnapped_wall_is_across_the_travel_direction():
    (x1, y1), (x2, y2) = wall_segment(0.0, 0.0, math.pi / 4, 0.5, GridParams(snap=False))
    assert abs((x2 - x1) * math.cos(math.pi / 4) + (y2 - y1) * math.sin(math.pi / 4)) < 1e-9
    assert abs(math.hypot(x2 - x1, y2 - y1) - 0.5) < 1e-9


def test_segment_points_cover_the_wall():
    pts = segment_points(((0.0, 0.0), (0.5, 0.0)), 0.025)
    assert len(pts) == 21 and pts[0] == (0.0, 0.0) and pts[-1] == (0.5, 0.0)


def test_near_cell_centre():
    # map frame starting at a cell centre: corners at 0.25 + k * 0.5
    assert near_cell_centre(0.0, -1.0, 0.5, 0.25, 0.25, 0.05)
    assert near_cell_centre(0.53, 0.02, 0.5, 0.25, 0.25, 0.05)
    assert not near_cell_centre(0.0, -0.85, 0.5, 0.25, 0.25, 0.05)


def test_backing_up_leg_is_not_on_the_way_back():
    h = PathHistory(0.02)
    for i in range(51):                 # drove east to x = 1.0
        h.add(i * 0.02, 0.0)
    for i in range(1, 16):              # backed up to x = 0.7 (recorded, not on the trail)
        h.add(1.0 - i * 0.02, 0.0, to_trail=False)
    h.rewind(0.7, 0.0)
    assert len(h.points) == 66
    assert abs(h.trail[-1][0] - 0.7) < 1e-9 and max(p[0] for p in h.trail) <= 0.7 + 1e-9
    back = h.backtrack(0.3)
    assert back[0][0] > back[-1][0]    # leads west, away from where it backed up from


def test_auto_direction_reverses_when_the_way_back_is_behind():
    f = PathFollower([(0.5, 0.0), (0.3, 0.0)], reverse=None)
    v, _, _ = f.step(0.5, 0.0, 0.0)
    assert v < 0 and f.reverse is True
    f = PathFollower([(0.5, 0.0), (0.7, 0.0)], reverse=None)
    v, _, _ = f.step(0.5, 0.0, 0.0)
    assert v > 0 and f.reverse is False


def test_cell_centre():
    from maze_recovery.backtrack import cell_centre
    assert cell_centre(-0.09, 0.01, 0.5, 0.25, 0.25) == (0.0, 0.0)
    assert cell_centre(0.37, -0.06, 0.5, 0.25, 0.25) == (0.5, 0.0)


def test_distance_along_uses_the_swept_strip():
    from maze_recovery.backtrack import distance_along
    pts = [(-0.16, 0.0), (0.0, 0.25), (0.0, -0.25), (0.4, 0.05)]
    assert distance_along(pts, (-1.0, 0.0), 0.10, 0.115) == 0.16   # wall behind
    assert distance_along(pts, (1.0, 0.0), 0.10, 0.115) == 0.4
    assert distance_along(pts, (0.0, 1.0), 0.10, 0.115) == 0.25    # sideways (mecanum)
    assert distance_along([(0.3, 0.3)], (1.0, 0.0), 0.10, 0.115) is None
