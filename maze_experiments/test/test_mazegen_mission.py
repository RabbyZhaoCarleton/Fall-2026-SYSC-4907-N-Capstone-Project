"""Tests for the proposal's mission features in Module A (params.py docstring).

entrance_opening, object_classes (exits with bins, objects at the entrance),
objects_per_class and wall_height_max. The key property: with all of them off,
nothing changes; with them on, every maze still meets AR3/AR4/AR8 and the
proposal's rules (one exit per class, bins outside the maze and below the lidar,
objects inside the start cell, an entrance that is never an exit).
"""

import itertools
import json
import math
import random
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from maze_experiments import configuration
from maze_experiments.mazegen import MazeParams, max_exits, validate
from maze_experiments.mazegen.files import (bin_pose, cell_centre, drop_pose, exit_gap_centre,
                                            wall_heights)
from maze_experiments.mazegen.generator import exit_boundary_index
from maze_experiments.mazegen.mazeset import build_files, generate_checked
from maze_experiments.mazegen.params import (BIN_DEPTH, BIN_HEIGHT, OBJECT_SIZE,
                                             blank_row_conflict, boundary_distance,
                                             boundary_segments, entrance_segments, exit_limit)
from maze_experiments.metrics.run_metrics import compute
from maze_experiments.profiles import load

CLASSES = ['red_cube', 'blue_cylinder', 'green_prism', 'yellow_sphere']


@pytest.fixture(scope='module')
def burger():
    return load('burger')


def proposal_params(**kw):
    """The proposal's maze (2.3.6, Figure 1): 5 m x 5 m, entrance lower left, 3 classes."""
    base = dict(width=5.0, length=5.0, corridor_width=0.48, wall_thickness=0.02,
                wall_height=0.25, wall_height_max=0.35, exits=3, min_exit_separation=3,
                start='fixed', start_cell=[0, 9], loop_fraction=0.1, entrance_opening=True,
                object_classes=CLASSES[:3], objects_per_class=2)
    base.update(kw)
    return MazeParams(**base)


# ------------------------------------------------------------------ off by default
def test_defaults_add_nothing(burger):
    """Mission fields at their defaults leave the params, files and world as they were."""
    p = MazeParams()
    assert set(p.to_dict()) == {'width', 'length', 'corridor_width', 'wall_thickness',
                                'wall_height', 'exits', 'min_exit_separation',
                                'allow_exit_in_start_cell', 'start', 'start_cell',
                                'loop_fraction'}
    maze, _ = generate_checked(p, 3)
    assert maze.entrance is None and maze.exit_classes == [None] * p.exits
    files = build_files(maze, 0, 3, [], burger)
    assert set(files) == {'world.sdf', 'layout.txt', 'maze.json', 'preview.png'}
    meta = json.loads(files['maze.json'])
    for key in ('entrance', 'classes', 'objects'):
        assert key not in meta
    assert 'heights' not in meta['walls']
    names = [m.get('name') for m in ET.fromstring(files['world.sdf']).iter('model')]
    assert all(n == 'ground_plane' or n.startswith('wall_') for n in names)
    # from_dict round trip with an old configuration (no mission keys)
    assert MazeParams.from_dict(p.to_dict()) == p


# ------------------------------------------------------------------ property test
def random_mission_params(rng):
    pitch = 0.5
    cols, rows = rng.randint(3, 12), rng.randint(3, 12)
    sep = rng.choice([1, 2, 3])
    classes = rng.sample(CLASSES, rng.randint(1, 4))
    mode = rng.choice(['fixed', 'random'])
    edge = [(c, r) for r in range(rows) for c in range(cols)
            if c in (0, cols - 1) or r in (0, rows - 1)]
    start = list(rng.choice(edge))
    p = MazeParams(width=cols * pitch, length=rows * pitch, exits=len(classes),
                   min_exit_separation=sep, start=mode, start_cell=start,
                   loop_fraction=rng.choice([0.0, 0.1, 0.3]), entrance_opening=True,
                   object_classes=classes, objects_per_class=rng.randint(0, 3),
                   wall_height=0.25, wall_height_max=rng.choice([0.0, 0.35]))
    return p


def test_property_500_mission_mazes(burger):
    rng = random.Random(4907)
    done = 0
    while done < 500:
        p = random_mission_params(rng)
        errors, _ = validate(p, burger)
        if errors:
            continue                      # e.g. too many exits for a small grid
        seed = rng.randrange(2 ** 40)
        maze, _ = generate_checked(p, seed)
        # AR4: everything reachable, the entrance is a gap in the start cell
        assert maze.check_reachable() == []
        assert len(maze.distances()) == maze.columns * maze.rows
        side, c, r = maze.entrance
        assert (c, r) == tuple(maze.start)
        assert (side, c, r) not in maze.exits
        # Outer-wall gaps: exactly the exits and the entrance
        gaps = sum(1 for _, s, cc, rr in boundary_segments(maze.columns, maze.rows)
                   if maze.is_gap(s, cc, rr))
        assert gaps == p.exits + 1
        # AR3 separation, including from the entrance; no row open on both sides
        perimeter = 2 * (maze.columns + maze.rows)
        openings = list(maze.exits) + [maze.entrance]
        idx = [exit_boundary_index(maze, e) for e in openings]
        for i, j in itertools.combinations(range(len(openings)), 2):
            assert boundary_distance(idx[i], idx[j], perimeter) >= p.min_exit_separation
            assert not blank_row_conflict((idx[i], *openings[i]), (idx[j], *openings[j]))
        # One exit per class
        assert sorted(maze.exit_classes) == sorted(p.object_classes)

        files = build_files(maze, 0, seed, [], burger)
        meta = json.loads(files['maze.json'])
        check_props(maze, meta, burger)
        check_scenario(meta, yaml.safe_load(files['scenario.yaml']))
        # AR8: same parameters and seed give the same bytes
        again, _ = generate_checked(p, seed)
        assert build_files(again, 0, seed, [], burger) == files
        done += 1


def check_props(maze, meta, profile):
    p = maze.params
    g = meta['grid']
    width, length = g['columns'] * g['pitch'], g['rows'] * g['pitch']
    t = p.wall_thickness
    # Bins: outside the outer wall, behind their own exit, lower than the lidar
    assert BIN_HEIGHT < profile.lidar_height
    for e in meta['exits']:
        b = e['bin']
        x, y = b['x'], b['y']
        outside = x < -t / 2 or x > width + t / 2 or y > t / 2 or y < -length - t / 2
        assert outside, e
        gx, gy = e['gap_centre']
        assert math.hypot(x - gx, y - gy) == pytest.approx(t / 2 + 0.03 + BIN_DEPTH / 2,
                                                           abs=1e-3)
        # The drop point is 5 cm inside the maze, in front of the exit
        d = e['drop_point']
        assert math.hypot(d['x'] - gx, d['y'] - gy) == pytest.approx(0.05, abs=1e-3)
        assert 0 < d['x'] < width and -length < d['y'] < 0
    # Objects: all of them, inside the start cell, clear of the robot and the walls
    assert len(meta['objects']) == p.object_count
    cx, cy = cell_centre(maze, *maze.start)
    half = p.corridor_width / 2
    for o in meta['objects']:
        dx, dy = o['x'] - cx, o['y'] - cy
        assert math.hypot(dx, dy) >= profile.footprint_radius + OBJECT_SIZE / 2 - 1e-6
        assert abs(dx) + OBJECT_SIZE / 2 <= half and abs(dy) + OBJECT_SIZE / 2 <= half
    for a, b in itertools.combinations(meta['objects'], 2):
        assert math.hypot(a['x'] - b['x'], a['y'] - b['y']) >= OBJECT_SIZE - 1e-6
    # Wall heights: one per box, inside the range
    if p.varied_wall_heights:
        hs = meta['walls']['heights']
        assert len(hs) == len(meta['walls']['boxes'])
        assert all(p.wall_height - 1e-9 <= h <= p.wall_height_max + 1e-9 for h in hs)


def check_scenario(meta, sc):
    """scenario.yaml matches maze_planning's scenario format and maze.json."""
    assert sc['start'] == pytest.approx(meta['spawn'], abs=1e-3)
    assert sc['classes'] == meta['classes']
    assert set(sc['exits']) == {e['id'] for e in meta['exits']}
    for e in meta['exits']:
        assert [sc['exits'][e['id']]['x'], sc['exits'][e['id']]['y']] == \
            pytest.approx(e['gap_centre'], abs=1e-3)
    assert [(o['id'], o['class']) for o in sc['objects']] == \
        [(o['id'], o['class']) for o in meta['objects']]
    for o in sc['objects']:
        assert o['class'] in sc['classes']


# ------------------------------------------------------------------ exit capacity
def brute_force_max(columns, rows, sep, start, entrance_seg):
    """Most exits with a fixed entrance, by trying every subset (tiny grids only)."""
    segs = [s for s in boundary_segments(columns, rows)
            if (s[2], s[3]) != tuple(start)]
    perimeter = 2 * (columns + rows)

    def ok(chosen):
        for a, b in itertools.combinations(chosen + [entrance_seg], 2):
            if boundary_distance(a[0], b[0], perimeter) < sep or blank_row_conflict(a, b):
                return False
        return True
    for k in range(len(segs), -1, -1):
        if any(ok(list(c)) for c in itertools.combinations(segs, k)):
            return k
    return 0


@pytest.mark.parametrize('columns,rows', [(2, 2), (3, 2), (3, 3), (4, 3)])
def test_max_exits_with_entrance_is_exact(columns, rows):
    for sep in (1, 2, 3):
        for start in [(c, r) for r in range(rows) for c in range(columns)
                      if c in (0, columns - 1) or r in (0, rows - 1)]:
            want = min(brute_force_max(columns, rows, sep, start, e)
                       for e in entrance_segments(columns, rows, start))
            assert max_exits(columns, rows, sep, start, False, entrance=True) == want, \
                (columns, rows, sep, start)


def test_full_capacity_generates(burger):
    """At exactly the limit the generator still finds a layout (greedy fallback)."""
    p = proposal_params(objects_per_class=1)
    limit = exit_limit(p)
    classes = [f'class_{i}' for i in range(limit)]
    p = proposal_params(object_classes=classes, exits=limit, objects_per_class=0)
    assert not validate(p, burger)[0]
    maze, _ = generate_checked(p, 11)
    assert len(maze.exits) == limit and maze.check_reachable() == []


# ------------------------------------------------------------------ validation
def test_validation(burger):
    assert validate(proposal_params(), burger) == ([], [])
    errs = validate(proposal_params(start_cell=[4, 4]), burger)[0]
    assert any('must touch the outer wall' in e for e in errs)
    errs = validate(proposal_params(exits=2), burger)[0]
    assert any('exits must equal the number of classes' in e for e in errs)
    errs = validate(proposal_params(object_classes=['a', 'a', 'b']), burger)[0]
    assert any('repeated' in e for e in errs)
    errs = validate(proposal_params(objects_per_class=10), burger)[0]
    assert any('do not fit in the start cell' in e for e in errs)
    errs = validate(proposal_params(wall_height_max=0.2), burger)[0]
    assert any('wall_height_max' in e for e in errs)
    # The proposal's physical maze only warns
    errs, warns = validate(proposal_params(wall_height=0.4, wall_height_max=0.0), burger)
    assert not errs and any('proposal 2.3.6' in w for w in warns)
    # A lidar lower than the bins would see them and close the exits
    low = load('burger')
    low.data = {**low.data, 'lidar': {**low.data['lidar'], 'mount_height': 0.11}}
    assert any('lidar' in e for e in validate(proposal_params(wall_height=0.25), low)[0])


def test_yaml_values_are_converted():
    p = MazeParams.from_dict({'entrance_opening': 'true', 'object_classes': 'a, b',
                              'objects_per_class': '3', 'wall_height_max': None, 'exits': 2})
    assert p.entrance_opening is True and p.object_classes == ['a', 'b']
    assert p.objects_per_class == 3 and p.wall_height_max == 0.0
    assert MazeParams.from_dict(p.to_dict()) == p


def test_object_classes_is_not_a_sweep():
    cfg = configuration.normalize({'name': 'x', 'maze_sets': [
        {'name': 's', 'maze': {'object_classes': ['a', 'b'], 'exits': 2}}]})
    sets = configuration.expand_sets(cfg)
    assert len(sets) == 1 and sets[0]['maze']['object_classes'] == ['a', 'b']
    cfg['maze_sets'][0]['maze']['object_classes'] = [['a'], ['a', 'b']]
    assert len(configuration.expand_sets(cfg)) == 2


# ------------------------------------------------------------------ geometry
def test_wall_heights_are_reproducible():
    p = proposal_params()
    a = wall_heights(p, 5, 50)
    assert a == wall_heights(p, 5, 50) and a != wall_heights(p, 6, 50)
    assert len(set(a)) > 3
    assert wall_heights(MazeParams(), 5, 4) == [0.3] * 4


def test_bin_and_drop_face_the_right_way(burger):
    maze, _ = generate_checked(proposal_params(), 2)
    for side, c, r in maze.exits:
        gx, gy = exit_gap_centre(maze, side, c, r)
        bx, by, byaw = bin_pose(maze, side, c, r)
        dx, dy, dyaw = drop_pose(maze, side, c, r)
        # The bin's front (its +x) points back at the exit; the drop pose faces out
        assert (math.cos(byaw), math.sin(byaw)) == pytest.approx(
            ((gx - bx) / math.hypot(gx - bx, gy - by), (gy - by) / math.hypot(gx - bx, gy - by)))
        assert (math.cos(dyaw), math.sin(dyaw)) == pytest.approx(
            ((gx - dx) / 0.05, (gy - dy) / 0.05), abs=1e-6)


# ------------------------------------------------------------------ metrics
def test_seeing_the_entrance_is_not_a_false_exit():
    from test_metrics import synthetic
    p = MazeParams(width=2.0, length=2.0, exits=2, start_cell=[0, 3], entrance_opening=True,
                   min_exit_separation=2)
    maze, _ = generate_checked(p, 4)
    meta = json.loads(build_files(maze, 0, 4, [])['maze.json'])
    ex = synthetic(meta)
    start = np.array([meta['spawn']['x'], meta['spawn']['y']])
    seen = tuple(np.array(meta['entrance']['gap_centre']) - start)
    ex.exits[-1] = (ex.exits[-1][0], list(ex.exits[-1][1]) + [seen])
    m = compute(ex, meta, {'outcome': 'complete', 'attempt': 1}, 0.105)
    assert m['exits']['found'] == 2 and m['exits']['false'] == 0
    assert m['exits']['entrance_detected'] is True
    assert m['outcome']['mission_success'] is True
