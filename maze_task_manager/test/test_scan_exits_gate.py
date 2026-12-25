import random

from maze_task_manager.core.exits import ExitRegistry
from maze_task_manager.core.gate import Gate
from maze_task_manager.core.scan import ObjectScan


def test_scan_merges_sightings_and_drops_flukes():
    random.seed(2)
    scan, true = ObjectScan(), [('red', .40, .10), ('red', .40, -.05), ('blue', .40, .02)]
    for k in range(30):
        for name, x, y in true:
            scan.add(name, 'e', x + random.gauss(0, .006), y + random.gauss(0, .006), k * .1)
    scan.add('green', 'e', 1.0, 1.0, 3.0)
    found = scan.objects()
    assert sorted(s.object_class for s in found) == ['blue', 'red', 'red']
    for s in found:
        assert any(abs(s.x - x) < .005 and abs(s.y - y) < .005 for n, x, y in true
                   if n == s.object_class)


def test_scan_ends_after_a_quiet_time_and_with_enough_objects():
    scan = ObjectScan(min_sightings=1)
    assert not scan.finished(100, 3)
    scan.add('red', 'e', 0, 0, 10)
    assert not scan.finished(12, 3) and scan.finished(13, 3)
    assert not scan.finished(13, 3, expected=2)


def test_exits_get_names_by_position():
    r = ExitRegistry({'exit_A': (1.7, 0.1), 'exit_B': (3.0, -0.8), 'exit_C': (9, 9)})
    assert r.named() == {}
    r.set_found([(1.75, 0.0), (3.0, -0.75), (0.0, -2.0)])
    assert r.named() == {'exit_A': (1.75, 0.0), 'exit_B': (3.0, -0.75)}
    assert r.unnamed() == [(0.0, -2.0)]


def test_a_sign_beats_the_file_and_no_exit_gets_two_names():
    r = ExitRegistry({'exit_A': (1.0, 0.0)})
    r.set_found([(1.0, 0.0)])
    r.add_label('exit_B', 1.1, 0.0)
    assert r.named() == {'exit_B': (1.0, 0.0)}


def test_gate_opens_only_when_the_last_reason_is_gone():
    g = Gate()
    assert not g.blocked
    assert g.block('a') and not g.block('a') and g.block('b')
    assert g.clear('a') and g.blocked and not g.clear('a')
    assert g.clear('b') and not g.blocked
