"""The mission: what the robot does, in which order, and what happens when a step fails.

No ROS in this file. Everything the mission needs from the outside goes through a `robot`
object: the ROS node on the real robot (ros/task_manager_node.py), a fake in the tests.

    WAITING -> EXPLORING -> SCANNING -> PLANNING -> DRIVING -> PICKING -> DRIVING -> PLACING
                                           ^                                           |
                                           +---------- until nothing is left ----------+--> DONE

Rules:
  * Before every trip the global planner is asked again, and only the first trip of its
    plan is carried out. The plan always starts from where the robot really is.
  * If a drive is interrupted (stop button, e-stop, lost Wi-Fi, a collision being handled),
    the mission waits at the gate and then plans again. That costs no attempt.
  * If something fails for good, its objects are marked FAILED and the others are still
    delivered.
  * If a person is needed, the mission says why and waits for Start.
"""

import time
from dataclasses import dataclass, field

# object states, the values of maze_interfaces/DeliveryObject
WAITING, CARRIED, DELIVERED, FAILED = 0, 1, 2, 3
# plan step actions, the values of maze_interfaces/PlanStep
TO_PICKUP, PICK, TO_EXIT, PLACE = 0, 1, 2, 3
ACTION_NAMES = {TO_PICKUP: 'drive to', PICK: 'pick up', TO_EXIT: 'drive to', PLACE: 'drop off'}
# results of robot.drive()
OK, FAIL, INTERRUPTED = 'ok', 'failed', 'interrupted'
# results of robot.plan()
PLAN_OK, NOTHING_TO_DO, NO_PLAN = 'ok', 'nothing to do', 'no plan'


@dataclass
class Item:
    """One object to deliver."""
    id: str
    object_class: str
    exit_id: str
    x: float
    y: float
    state: int = WAITING


@dataclass
class Step:
    action: int
    trip: int
    object_id: str
    exit_id: str
    target: object              # goal pose; the mission only passes it on
    estimate: float = 0.0       # s


@dataclass
class Plan:
    status: str
    steps: list = field(default_factory=list)
    message: str = ''
    left_out: dict = field(default_factory=dict)        # object id -> reason


@dataclass
class Rules:
    nav_attempts: int = 4       # drives to one place before giving it up
    pick_attempts: int = 5      # proposal 2.3.4
    plan_attempts: int = 3
    exit_wait: float = 30.0     # s to wait for exits the objects need
    time_limit: float = 1800.0  # s, NFR-4: only reported
    wait_for_exploration: bool = True


class Stopped(Exception):
    """The program is shutting down."""


class Mission:
    def __init__(self, robot, gate, rules=None, clock=time.monotonic, sleep=time.sleep):
        self.robot, self.gate, self.rules = robot, gate, rules or Rules()
        self.clock, self.sleep = clock, sleep
        self.items = []
        self.state = 'WAITING'
        self.trip_times = []            # s, finished trips
        self.records = []               # one dict per step, for the log file
        self.failures = {}              # place -> failed drives
        self.started = 0.0
        self.said_late = False

    # -------------------------------------------------------------- helpers
    def set_state(self, state):
        self.state = state
        self.robot.show_state(state)

    def item(self, object_id):
        return next(i for i in self.items if i.id == object_id)

    def mark(self, items, state):
        for i in items:
            i.state = state
        self.robot.show_objects(self.items)

    def wait_until_allowed(self):
        """Wait at the gate. Returns True if it had to wait."""
        waited, back_to = False, self.state
        while not self.gate.wait(0.1):
            waited = True
            if self.state != 'PAUSED':
                self.set_state('PAUSED')
            if self.robot.shutting_down():
                raise Stopped
        if self.robot.shutting_down():
            raise Stopped
        if waited:
            self.set_state(back_to)
        return waited

    def need_help(self, why):
        """Stop, say why, and wait until someone presses Start."""
        self.robot.say(f'Help needed: {why} Press Start to continue.')
        self.gate.block('needs help', why)
        self.wait_until_allowed()

    # -------------------------------------------------------------- the mission
    def run(self):
        """One complete mission. Returns True if every object was delivered."""
        self.started = self.clock()
        if self.rules.wait_for_exploration:
            self.set_state('EXPLORING')
            self.robot.say('Mission started. Waiting for the robot to finish exploring.')
            while not self.robot.exploration_finished():
                self.wait_until_allowed()
                self.sleep(0.2)
        self.go_to_scan_place()
        self.scan()
        self.wait_for_exits()
        self.deliver_all()
        return self.finish()

    def go_to_scan_place(self):
        target = self.robot.scan_place()
        if target is None:
            return
        self.robot.say('Driving to the entrance to look at the objects.')
        while True:
            if self.drive('the entrance', target) == OK:
                return
            if self.failures.get('the entrance', 0) >= self.rules.nav_attempts:
                self.need_help('the robot cannot get back to the entrance. Put it there.')
                self.failures.pop('the entrance')
                return

    def scan(self):
        self.set_state('SCANNING')
        self.robot.say('Scanning the objects at the entrance.')
        while True:
            self.wait_until_allowed()
            self.items, complete = self.robot.scan_objects()
            if self.items and not complete:
                self.robot.show_objects(self.items)
                self.need_help(f'only {len(self.items)} objects were recognised. Continuing '
                               'delivers just those.')
            if self.items:
                break
            self.need_help('no object was recognised at the entrance. Check the camera, the '
                           'light and the classifier.')
        self.robot.show_objects(self.items)
        self.robot.say(f'Found {len(self.items)} objects: ' + ', '.join(
            f'{i.id} = {i.object_class} for {i.exit_id}' for i in self.items) + '.')

    def wait_for_exits(self):
        needed = {i.exit_id for i in self.items}
        deadline = self.clock() + self.rules.exit_wait
        while not needed <= set(self.robot.exit_names()) and self.clock() < deadline:
            self.wait_until_allowed()
            self.sleep(0.2)
        missing = sorted(needed - set(self.robot.exit_names()))
        if missing:
            # Proposal 2.3.1: fewer exits than expected -> ask for help.
            self.need_help(f'{", ".join(missing)} was not found or has no name '
                           f'({self.robot.describe_exits()}). Continuing leaves its objects behind.')

    def deliver_all(self):
        began = None        # start of the current trip, kept while it is interrupted or retried
        while True:
            self.wait_until_allowed()
            self.set_state('PLANNING')
            plan = self.get_plan()
            if plan is None:
                continue                        # someone helped: try again
            if plan.status == NOTHING_TO_DO or not plan.steps:
                if plan.left_out:
                    self.mark([i for i in self.items if i.id in plan.left_out], FAILED)
                    self.robot.say('Left behind: ' + '; '.join(
                        f'{k} ({why})' for k, why in plan.left_out.items()) + '.')
                return
            trip = [s for s in plan.steps if s.trip == plan.steps[0].trip]
            began = self.clock() if began is None else began
            if self.do_trip(trip):
                self.trip_times.append(self.clock() - began)
                began = None
                done = sum(i.state == DELIVERED for i in self.items)
                self.robot.say(f'{done} of {len(self.items)} delivered. This trip took '
                               f'{self.trip_times[-1]:.0f} s.')
            self.check_time()

    def get_plan(self):
        """A plan, or None after a person had to help."""
        plan = None
        for _ in range(self.rules.plan_attempts):
            plan = self.robot.plan()
            for _ in range(10):
                if plan is None or not self.outdated(plan):
                    break
                self.sleep(0.2)
                plan = self.robot.plan()
            if plan is not None and plan.status != NO_PLAN:
                return plan
            self.sleep(2.0)
            self.wait_until_allowed()
        why = plan.message if plan is not None else 'the global planner does not answer'
        self.need_help(f'no delivery plan ({why}).')
        return None

    def outdated(self, plan):
        """True if the planner hasn't received the latest object states yet.

        They travel on a topic and the request on a service, and ROS doesn't promise that
        the topic arrives first. Following such a plan could fetch a delivered object again.
        """
        state = {i.id: i.state for i in self.items}
        picked = {s.object_id for s in plan.steps if s.action == PICK}
        planned = {s.object_id for s in plan.steps if s.action == PLACE} | set(plan.left_out)
        if any(state.get(k) != WAITING for k in picked):
            return True
        if any(state.get(k) not in (WAITING, CARRIED) for k in planned):
            return True
        open_items = {k for k, v in state.items() if v in (WAITING, CARRIED)}
        return plan.status != NO_PLAN and not open_items <= planned

    def do_trip(self, steps):
        """Returns False if it ended early; the caller then plans again."""
        for s in steps:
            self.wait_until_allowed()
            began = self.clock()
            if s.action in (TO_PICKUP, TO_EXIT):
                place = s.object_id if s.action == TO_PICKUP else s.exit_id
                self.robot.say(f'Driving to {place}.')
                result = self.drive(place, s.target)
                if result == FAIL:
                    self.maybe_give_up(s, place)
            elif s.action == PICK:
                result = self.pick(self.item(s.object_id))
            else:
                result = self.place(self.item(s.object_id))
            self.records.append({
                'trip': len(self.trip_times) + 1, 'step': ACTION_NAMES[s.action],
                'object': s.object_id, 'exit': s.exit_id, 'estimate_s': round(s.estimate, 1),
                'took_s': round(self.clock() - began, 1), 'result': result})
            if result != OK:
                return False
        return True

    def drive(self, place, target):
        self.wait_until_allowed()
        self.set_state('DRIVING')
        result = self.robot.drive(target)
        if result == FAIL:
            self.failures[place] = self.failures.get(place, 0) + 1
            self.robot.say(f'Could not reach {place} (attempt {self.failures[place]} of '
                           f'{self.rules.nav_attempts}).')
            self.sleep(1.0)     # lets collision_recovery step in and close the gate
        elif result == OK:
            self.failures.pop(place, None)
        return result

    def maybe_give_up(self, step, place):
        if self.failures[place] < self.rules.nav_attempts:
            return
        if step.action == TO_PICKUP:
            lost = [self.item(step.object_id)]
        else:                           # everything still going to that exit
            lost = [i for i in self.items
                    if i.exit_id == step.exit_id and i.state in (WAITING, CARRIED)]
        carried = [i.id for i in lost if i.state == CARRIED]
        self.mark(lost, FAILED)
        self.robot.say(f'Giving up on {place}: {", ".join(i.id for i in lost)} not delivered.')
        if carried:
            # It is still on the robot; the next pickup would find the gripper full.
            self.need_help(f'take {", ".join(carried)} off the robot.')

    def pick(self, item):
        self.set_state('PICKING')
        arm = self.robot.manipulator
        attempts = self.rules.pick_attempts if arm.automatic else 1
        for k in range(attempts):
            self.wait_until_allowed()
            if arm.pick(item):
                self.mark([item], CARRIED)
                return OK
            if attempts > 1:
                self.robot.say(f'Pickup of {item.id} failed ({k + 1} of {attempts}).')
        self.mark([item], FAILED)
        if arm.automatic:               # proposal 2.3.4: stop and ask after 5 failures
            self.need_help(f'{item.id} could not be picked up {attempts} times.')
        else:
            self.robot.say(f'{item.id} skipped.')
        return FAIL

    def place(self, item):
        self.set_state('PLACING')
        if self.robot.manipulator.place(item):
            self.mark([item], DELIVERED)
            return OK
        self.mark([item], FAILED)
        self.need_help(f'{item.id} could not be dropped off. Make sure the robot is empty.')
        return FAIL

    # -------------------------------------------------------------- the end
    def check_time(self):
        if not self.said_late and self.clock() - self.started > self.rules.time_limit:
            self.said_late = True
            self.robot.say(f'Over the time limit of {self.rules.time_limit / 60:.0f} minutes. '
                           'Continuing.')

    def finish(self):
        done = [i for i in self.items if i.state == DELIVERED]
        text = (f'Mission over: {len(done)} of {len(self.items)} delivered in '
                f'{(self.clock() - self.started) / 60:.1f} min.')
        if len(self.trip_times) > 1:    # proposal 2.7: later deliveries vs the first
            first, later = self.trip_times[0], self.trip_times[1:]
            text += f' First trip {first:.0f} s, later ones {sum(later) / len(later):.0f} s on average.'
        failed = [i.id for i in self.items if i.state != DELIVERED]
        if failed:
            text += f' Not delivered: {", ".join(failed)}.'
        self.set_state('DONE')
        self.robot.say(text)
        return not failed
