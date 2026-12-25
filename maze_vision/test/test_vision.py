import math
import os

import cv2
import numpy as np
import pytest
import yaml

from maze_vision.classifier import Classifier, Settings
from maze_vision.color_range import hsv_range
from maze_vision.evaluate import evaluate, synthetic
from maze_vision.geometry import Camera
from maze_vision.synthetic import render
from maze_vision.tracker import Tracker

with open(os.path.join(os.path.dirname(__file__), '../config/objects.yaml')) as f:
    CONFIG = yaml.safe_load(f)
CAMERA = Camera.from_fov(640, 480, 66, x=0.1, z=0.15, pitch=math.radians(25))
CUBE = dict(kind='cube', color='red', x=0.42, y=0.10, yaw=0.4, size=0.045)
CYLINDER = dict(kind='cylinder', color='blue', x=0.40, y=0.0, size=0.045)
PRISM = dict(kind='prism', color='green', x=0.42, y=-0.10, yaw=0.3, size=0.05)


@pytest.fixture
def classifier():
    return Classifier(Settings.from_dict(CONFIG), CAMERA)


def test_floor_point_is_the_inverse_of_project():
    for p in ((0.3, 0.1), (0.8, -0.2), (0.25, 0.0)):
        u, v = CAMERA.project(*p, 0.0)
        assert CAMERA.floor_point(u, v)[:2] == pytest.approx(p)
    assert Camera.from_fov(640, 480, 66, z=0.15).floor_point(320, 100) is None     # horizon


def test_three_objects_at_once(classifier):
    found = classifier.detect(render(CAMERA, [CUBE, CYLINDER, PRISM]))
    assert {d.object_class: d.exit_id for d in found} == {
        'red_cube': 'exit_A', 'blue_cylinder': 'exit_B', 'green_prism': 'exit_C'}
    for o, name in ((CUBE, 'red_cube'), (CYLINDER, 'blue_cylinder'), (PRISM, 'green_prism')):
        d = next(d for d in found if d.object_class == name)
        assert (d.x, d.y) == pytest.approx((o['x'], o['y']), abs=0.015)


def test_accuracy_on_drawn_pictures(classifier):
    """All poses, five kinds of light, three backgrounds, and pictures without an object."""
    rows = evaluate(classifier, synthetic(400, CAMERA, seed=7))
    assert sum(r[0] == r[2] for r in rows) / len(rows) >= 0.95
    # A miss is harmless (it looks again); the wrong exit is not.
    wrong = [r for r in rows if r[2] not in ('none', r[0])]
    assert not wrong


@pytest.mark.parametrize('background', ['cardboard', 'paper', 'lab'])
def test_no_false_detections_on_empty_scenes(classifier, background):
    for seed in range(10):
        for light in (0.5, 1.0, 1.4):
            assert classifier.detect(render(CAMERA, [], background, light, 0.15, seed=seed)) == []


def test_shape_decides_when_two_classes_share_a_color():
    config = yaml.safe_load(yaml.safe_dump(CONFIG))
    config['classes']['blue_cube'] = {'color': 'blue', 'exit': 'exit_D',
                                      'shapes': ['square', 'rectangle', 'polygon']}
    c = Classifier(Settings.from_dict(config), CAMERA)
    names = set()
    for seed in range(20):
        yaw = seed * 0.3
        d = c.detect(render(CAMERA, [dict(CUBE, color='blue', yaw=yaw, x=0.3, y=0)], seed=seed))
        names |= {x.object_class for x in d}
        d = c.detect(render(CAMERA, [dict(CYLINDER, x=0.3)], seed=seed))
        assert {x.object_class for x in d} <= {'blue_cylinder', ''}
    assert names <= {'blue_cube', ''} and 'blue_cube' in names


def test_size_and_cut_off_objects_are_rejected(classifier):
    big = classifier.detect(render(CAMERA, [dict(CUBE, x=0.6, y=0, size=0.15)]))
    assert [d.object_class for d in big] == [''] and 'cm' in big[0].reason
    assert classifier.detect(render(CAMERA, [dict(CUBE, x=0.3, y=0.135)])) == []


def test_large_pictures_give_full_size_pixels(classifier):
    camera = CAMERA.scaled(1280, 960)
    c = Classifier(classifier.settings, camera)
    d = c.detect(render(camera, [CYLINDER]))[0]
    u, v = camera.project(0.40, 0, 0.022)
    assert abs(d.bbox[0] + d.bbox[2] / 2 - u) < 6 and abs(d.bbox[1] + d.bbox[3] / 2 - v) < 12


def test_tracker_needs_five_equal_frames(classifier):
    a = classifier.detect(render(CAMERA, [CUBE]))
    t = Tracker(5, 3.0)
    for k in range(4):
        t.update(a, 640, k * 0.1)
        assert not t.target().confirmed
    t.update([], 640, 0.4)                      # one miss: start again
    for k in range(5):
        assert not any(x.confirmed for x in t.tracks)
        t.update(a, 640, 0.5 + k * 0.1)
    assert t.target().confirmed
    t.update([], 640, 1.1)
    t.update(a, 640, 1.2)
    assert t.target().confirmed                 # a flicker is forgiven once confirmed


def test_tracker_asks_for_a_new_view_after_three_seconds(classifier):
    a = classifier.detect(render(CAMERA, [CUBE]))
    t = Tracker(5, 3.0)
    for k in range(40):
        t.update(a if k % 2 == 0 else [], 640, k * 0.1)
    assert t.timed_out(3.9) and not t.timed_out(2.0)


def test_color_range_handles_red_wrapping_around():
    image = render(CAMERA, [dict(CUBE, x=0.3, y=0, yaw=0, size=0.06)])
    u, v = (int(k) for k in CAMERA.project(0.27, 0, 0.03))
    pixels = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)[v - 8:v + 8, u - 8:u + 8].reshape(-1, 3)
    ranges = hsv_range(pixels)
    inside = np.zeros(len(pixels), bool)
    for low, high in ranges:
        inside |= ((pixels >= low) & (pixels <= high)).all(axis=1)
    assert inside.mean() > 0.95
    assert len(hsv_range(np.array([[1, 200, 200], [178, 200, 200]] * 20, np.uint8))) == 2
