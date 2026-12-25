"""The mission logic with a fake robot: no ROS, no waiting."""

import threading

import pytest

from maze_task_manager.core import mission as m
from maze_task_manager.core.gate import Gate


class Arm:
    def __init__(self, automatic=True):
        self.automatic, self.pick_results, self.place_results, self.picks = automatic, [], [], 0

    def pick(self, item):
        self.picks += 1
        return self.pick_results.pop(0) if self.pick_results else True

    def place(self, item):
        return self.place_results.pop(0) if self.place_results else True


class FakeRobot:
    """Plans one trip per object, in order. Whenever the mission asks for help, a "person"
    presses Start (unless helpful = False)."""

    def __init__(self, objects=3, automatic=True):
        self.manipulator = Arm(automatic)
        self.items = [m.Item(f'obj_{k}', 'cube', f'exit_{"ABC"[k % 3]}', 0, 0)
                      for k in range(objects)]
        self.exits = ['exit_A', 'exit_B', 'exit_C']
        self.drive_results = {}         # place -> list of results; then always OK
        self.log, self.drives, self.states = [], [], []
        self.snapshots = []
        self.gate, self.helped = None, 0
        self.quit = False
        self.plans = []                 # prepared plans, used before the normal ones
        self.on_drive = None

    def shutting_down(self): return self.quit
    def show_state(self, s): self.states.append(s)
    def show_objects(self, items): self.snapshots.append([i.state for i in items])
    def exploration_finished(self): return True
    def scan_place(self): return 'scan'
    def scan_objects(self): return self.items, True
    def exit_names(self): return self.exits
    def describe_exits(self): return 'none'

    def say(self, text):
        self.log.append(text)
        if text.startswith('Help needed'):
            self.helped += 1
            threading.Timer(0.02, lambda: self.gate.clear('needs help')).start()

    def drive(self, target):
        self.drives.append(target)
        if self.on_drive:
            r = self.on_drive(target)
            if r:
                return r
        left = self.drive_results.get(target, [])
        return left.pop(0) if left else m.OK

    def plan(self):
        if self.plans:
            return self.plans.pop(0)
        steps, trip, left_out = [], 0, {}
        todo = sorted((i for i in self.items if i.state in (m.WAITING, m.CARRIED)),
                      key=lambda i: -i.state)
        for i in todo:
            if i.exit_id not in self.exits:
                left_out[i.id] = 'exit not found'
                continue
            if i.state == m.WAITING:
                steps += [m.Step(m.TO_PICKUP, trip, i.id, '', i.id), m.Step(m.PICK, trip, i.id, '', None)]
            steps += [m.Step(m.TO_EXIT, trip, '', i.exit_id, i.exit_id),
                      m.Step(m.PLACE, trip, i.id, i.exit_id, None)]
            trip += 1
        return m.Plan(m.PLAN_OK if steps else m.NOTHING_TO_DO, steps, '', left_out)


def make(robot, **rules):
    robot.gate = Gate()
    t = [0.0]

    def sleep(s):
        t[0] += s
    return m.Mission(robot, robot.gate, m.Rules(**rules), clock=lambda: t[0], sleep=sleep)


def test_everything_delivered():
    r = FakeRobot()
    mission = make(r)
    assert mission.run()
    assert r.helped == 0 and len(mission.trip_times) == 3
    assert r.drives == ['scan', 'obj_0', 'exit_A', 'obj_1', 'exit_B', 'obj_2', 'exit_C']
    assert r.states[-1] == 'DONE' and len(mission.records) == 12
    # never more than one object on the robot
    assert max(s.count(m.CARRIED) for s in r.snapshots) == 1


def test_a_failed_drive_is_tried_again_without_picking_up_twice():
    r = FakeRobot()
    r.drive_results = {'exit_A': [m.FAIL, m.FAIL]}
    assert make(r).run()
    assert r.manipulator.picks == 3 and r.drives.count('exit_A') == 3


def test_trip_time_includes_the_retries():
    r = FakeRobot(1)
    r.drive_results = {'exit_A': [m.FAIL, m.FAIL]}      # each failure costs one second
    mission = make(r)
    mission.run()
    assert mission.trip_times == [2.0]


def test_unreachable_exit_gives_up_only_its_objects():
    r = FakeRobot(4)                                # obj_0 and obj_3 go to exit_A
    r.drive_results = {'exit_A': [m.FAIL] * 99}
    assert not make(r).run()
    assert [i.state for i in r.items] == [m.FAILED, m.DELIVERED, m.DELIVERED, m.FAILED]
    assert r.helped == 1 and any('take obj_0 off' in x for x in r.log)
    assert r.drives.count('exit_A') == 4


def test_unreachable_object_is_skipped_without_help():
    r = FakeRobot()
    r.drive_results = {'obj_1': [m.FAIL] * 99}
    assert not make(r).run()
    assert [i.state for i in r.items] == [m.DELIVERED, m.FAILED, m.DELIVERED] and r.helped == 0


def test_interruptions_cost_no_attempts():
    r = FakeRobot(1)
    r.drive_results = {'exit_A': [m.INTERRUPTED] * 20}
    assert make(r).run() and r.helped == 0


def test_five_failed_pickups_ask_for_help_then_go_on():
    r = FakeRobot()
    r.manipulator.pick_results = [False] * 5
    assert not make(r).run()
    assert r.manipulator.picks == 5 + 2 and r.helped == 1
    assert [i.state for i in r.items] == [m.FAILED, m.DELIVERED, m.DELIVERED]


def test_pickup_succeeds_on_a_later_attempt():
    r = FakeRobot(1)
    r.manipulator.pick_results = [False, False, True]
    assert make(r).run()


def test_a_person_rejecting_an_object_is_asked_once():
    r = FakeRobot(2, automatic=False)
    r.manipulator.pick_results = [False]
    assert not make(r).run()
    assert r.manipulator.picks == 2 and r.helped == 0


def test_failed_drop_off_asks_for_help():
    r = FakeRobot(2)
    r.manipulator.place_results = [False]
    assert not make(r).run()
    assert [i.state for i in r.items] == [m.FAILED, m.DELIVERED] and r.helped == 1


def test_missing_exit_asks_for_help_and_leaves_its_objects():
    r = FakeRobot()
    r.exits = ['exit_A', 'exit_B']
    assert not make(r).run()
    assert [i.state for i in r.items] == [m.DELIVERED, m.DELIVERED, m.FAILED]
    assert r.helped == 1 and any('exit_C was not found' in x for x in r.log)


def test_planner_trouble_asks_for_help_and_recovers():
    r = FakeRobot(1)
    r.plans = [None, m.Plan(m.NO_PLAN, message='no costmap'), None]
    assert make(r).run() and r.helped == 1


def test_a_plan_made_before_the_last_delivery_is_not_followed():
    r = FakeRobot(2)
    normal, old = r.plan, []

    def plan():                                 # every answer first arrives one step late
        fresh = normal()
        old.append(fresh)
        return old[-2] if len(old) > 1 and len(old) % 2 == 0 else fresh
    r.plan = plan
    assert make(r).run()
    assert r.manipulator.picks == 2 and r.drives.count('obj_0') == 1


def test_no_objects_asks_for_help_and_scans_again():
    r = FakeRobot(1)
    items, answers = r.items, [([], False), ([], False)]
    r.scan_objects = lambda: answers.pop() if answers else (items, True)
    assert make(r).run() and r.helped == 2


def test_nothing_moves_while_the_gate_is_closed():
    r = FakeRobot(1)
    mission = make(r)

    def on_drive(target):
        if target == 'exit_A' and r.drives.count('exit_A') == 1:
            r.gate.block('emergency stop')
            r.gate.block('stopped')
            return m.INTERRUPTED
    r.on_drive = on_drive
    t = threading.Thread(target=mission.run)
    t.start()
    t.join(0.4)
    count = len(r.drives)
    assert t.is_alive() and r.states[-1] == 'PAUSED'
    r.gate.clear('emergency stop')              # one reason is left
    t.join(0.4)
    assert t.is_alive() and len(r.drives) == count
    r.gate.clear('stopped')
    t.join(5)
    assert not t.is_alive() and r.items[0].state == m.DELIVERED
    assert r.manipulator.picks == 1


def test_shutdown_while_paused():
    r = FakeRobot()
    mission = make(r)
    r.gate.block('stopped')
    r.quit = True
    with pytest.raises(m.Stopped):
        mission.run()


def test_time_limit_is_reported_once():
    r = FakeRobot()
    r.drive_results = {'obj_0': [m.FAIL]}       # each failure adds a second to the clock
    make(r, time_limit=0.5).run()
    assert sum('Over the time limit' in x for x in r.log) == 1
