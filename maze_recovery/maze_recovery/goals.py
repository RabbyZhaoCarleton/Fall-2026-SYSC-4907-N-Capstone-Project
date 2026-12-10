"""Counting Nav2 goals that fail in a row. No ROS imports.

Nav2 reports a goal that a newer one replaced (explore_lite preempting its own
goal) as ABORTED with error code 0, and a goal that was cancelled as CANCELED.
Neither means the robot couldn't get there, so neither counts or resets the
count. Errors that are about the goal rather than the robot (ignored_codes, e.g.
208 NO_VALID_PATH: that frontier can't be reached from here) don't count or
reset it either. A goal that succeeds resets it.
"""

SUCCEEDED, CANCELED, ABORTED = 4, 5, 6   # action_msgs/msg/GoalStatus


class GoalFailureCounter:

    def __init__(self, limit=2, ignored_codes=()):
        self.limit = limit          # 0 disables
        self.ignored_codes = set(ignored_codes)
        self.failures = 0
        self._seen = set()          # goal ids whose outcome was counted

    def is_new_end(self, goal_id, status):
        """True the first time a goal is seen finished (any terminal status)."""
        if status not in (SUCCEEDED, CANCELED, ABORTED) or goal_id in self._seen:
            return False
        self._seen.add(goal_id)
        if len(self._seen) > 1000:   # status arrays only hold recent goals
            self._seen = set(list(self._seen)[-500:])
        return True

    def record(self, status, error_code=None):
        """Record a finished goal. Returns True when `limit` failed in a row.

        error_code is the result's error code for an ABORTED goal (None if it
        couldn't be read; then the abort counts).
        """
        if status == SUCCEEDED:
            self.failures = 0
        elif status == ABORTED and error_code != 0 and error_code not in self.ignored_codes:
            self.failures += 1
            if self.limit > 0 and self.failures >= self.limit:
                self.failures = 0
                return True
        return False

    def reset(self):
        self.failures = 0
