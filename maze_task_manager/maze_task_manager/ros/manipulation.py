"""How objects get onto and off the robot.

The robotic arm is on hold, so a person does it for now. When the arm is back, add a class
with the same two methods that calls the arm's action server, and choose it in MANIPULATORS.
Nothing else in the task manager has to change.
"""

import threading
import time


class Manipulator:
    automatic = True        # True: worth trying again by itself; False: a person decides

    def pick(self, item):
        """Put item on the robot. Returns True once it is there."""
        raise NotImplementedError

    def place(self, item):
        """Take item off the robot, into the bin of its exit. Returns True when done."""
        raise NotImplementedError


class OperatorManipulator(Manipulator):
    """Asks a person, and waits for the ~/confirm or ~/reject service."""
    automatic = False

    def __init__(self, node):
        self.node = node
        self._answer = threading.Event()
        self._yes = False
        self.asking = False

    def answer(self, yes):
        """Called by the services. Returns False if nothing was being asked."""
        if not self.asking:
            return False
        self._yes, self.asking = yes, False
        self._answer.set()
        return True

    def _ask(self, text):
        self._answer.clear()
        self.asking = True
        self.node.say(f'{text} Then call /task_manager/confirm (or reject).')
        while not self._answer.wait(0.2):
            if self.node.shutting_down():
                return False
        return self._yes

    def pick(self, item):
        return self._ask(f'Please put {item.id} ({item.object_class}) on the robot.')

    def place(self, item):
        return self._ask(f'Please take {item.id} ({item.object_class}) off and put it in the '
                         f'bin of {item.exit_id}.')


class TimedManipulator(Manipulator):
    """Simulation: always works, after pick_time / place_time seconds."""

    def __init__(self, node):
        self.pick_time = node.declare_parameter('sim_pick_time', 3.0).value
        self.place_time = node.declare_parameter('sim_place_time', 2.0).value

    def pick(self, item):
        time.sleep(self.pick_time)
        return True

    def place(self, item):
        time.sleep(self.place_time)
        return True


MANIPULATORS = {'operator': OperatorManipulator, 'simulated': TimedManipulator}
