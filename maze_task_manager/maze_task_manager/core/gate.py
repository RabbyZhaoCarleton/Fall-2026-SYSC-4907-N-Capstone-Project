"""The gate: everything that can make the robot wait, in one place.

The mission may only drive while no reason to wait is active. Several can be active at
once (someone pressed Stop *and* the Wi-Fi is gone), and the robot must not move until the
last one is gone. That is why this is a set of reasons and not one paused flag.
"""

import threading

# These need a person to press Start or Resume. All others end by themselves.
NEEDS_RESUME = ('stopped', 'needs help')


class Gate:
    def __init__(self):
        self._lock = threading.Lock()
        self._reasons = {}              # reason -> explanation
        self._open = threading.Event()
        self._open.set()

    def block(self, reason, text=''):
        """Returns True if this reason is new."""
        with self._lock:
            new = reason not in self._reasons
            self._reasons[reason] = text
            self._open.clear()
            return new

    def clear(self, *reasons):
        """Returns True if any of them was active."""
        with self._lock:
            active = [r for r in reasons if self._reasons.pop(r, None) is not None]
            if not self._reasons:
                self._open.set()
            return bool(active)

    @property
    def blocked(self):
        return not self._open.is_set()

    def reasons(self):
        with self._lock:
            return dict(self._reasons)

    def wait(self, timeout=None):
        return self._open.wait(timeout)
