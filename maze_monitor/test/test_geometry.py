import math

from maze_monitor.analysis.geometry import Footprint, Pose2D, direction_name, wrap


def test_wrap():
    assert abs(wrap(3 * math.pi) - (-math.pi)) < 1e-9
    assert abs(wrap(0.5)) - 0.5 < 1e-9


def test_compose():
    a = Pose2D(1.0, 0.0, math.pi / 2)
    b = Pose2D(1.0, 0.0, 0.0)
    c = a.compose(b)
    assert abs(c.x - 1.0) < 1e-9 and abs(c.y - 1.0) < 1e-9


def test_direction_names():
    assert direction_name(0.0) == 'ahead'
    assert direction_name(math.radians(45)) == 'front left'
    assert direction_name(math.radians(-90)) == 'right'
    assert direction_name(math.radians(180)) == 'behind'


MECANUM = Footprint(length=0.200, width=0.150, lidar_x=-0.030)


def test_rectangle_clearance_uses_lidar_offset():
    fp = MECANUM
    # Wall 0.20 m ahead of the lidar: 0.17 m ahead of the centre, 0.07 m from the front.
    x, y = fp.to_chassis(0.20, 0.0)
    assert abs(float(fp.clearance(x, y)) - 0.07) < 1e-9
    # Wall 0.20 m to the left of the lidar: 0.125 m from the left side.
    x, y = fp.to_chassis(0.20, math.pi / 2)
    assert abs(float(fp.clearance(x, y)) - 0.125) < 1e-9
    # Wall 0.20 m behind the lidar: 0.23 m behind the centre, 0.13 m from the back.
    x, y = fp.to_chassis(0.20, math.pi)
    assert abs(float(fp.clearance(x, y)) - 0.13) < 1e-9


def test_rectangle_clearance_at_corner_and_inside():
    fp = MECANUM
    assert abs(float(fp.clearance(0.13, 0.115)) - 0.05) < 1e-9  # 3-4-5 from the front-left corner
    assert abs(float(fp.clearance(0.09, 0.0)) - (-0.01)) < 1e-9


def test_ray_exit_and_point_at():
    fp = MECANUM
    assert abs(float(fp.ray_exit(0.0)) - 0.13) < 1e-9
    assert abs(float(fp.ray_exit(math.pi)) - 0.07) < 1e-9
    assert abs(float(fp.ray_exit(math.pi / 2)) - 0.075) < 1e-9
    x, y = fp.point_at(math.atan2(0.115, 0.13), 0.05)
    assert abs(x - 0.13) < 1e-6 and abs(y - 0.115) < 1e-6
    assert fp.closest_point(0.13, 0.115) == (0.1, 0.075)


def test_circle_footprint_matches_old_radius_rule():
    fp = Footprint(radius=0.105)
    x, y = fp.to_chassis(0.30, 1.0)
    assert abs(float(fp.clearance(x, y)) - 0.195) < 1e-9
    assert abs(float(fp.ray_exit(2.0)) - 0.105) < 1e-9


def test_config_footprint(tmp_path):
    from maze_monitor.config import Config
    fp = Config.load().footprint
    assert not fp.is_circle and fp.length == 0.2 and fp.width == 0.15 and fp.lidar_x == -0.03
    old = tmp_path / 'old.yaml'
    old.write_text('robot:\n  radius: 0.105\n')
    fp = Config.load(str(old)).footprint
    assert fp.is_circle and fp.radius == 0.105 and fp.lidar_x == 0.0
    new = tmp_path / 'new.yaml'
    new.write_text('robot:\n  length: 0.3\n  radius: 0.105\n')
    fp = Config.load(str(new)).footprint
    assert not fp.is_circle and fp.length == 0.3 and fp.width == 0.15
