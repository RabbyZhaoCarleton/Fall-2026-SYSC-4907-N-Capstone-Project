"""Turns the classifier's results into the list of objects waiting at the entrance."""

import math
from dataclasses import dataclass


@dataclass
class Sighting:
    object_class: str
    exit_id: str
    x: float
    y: float
    count: int = 1


class ObjectScan:
    """Collects confirmed sightings while the robot looks at the objects.

    The same object is reported about 10 times a second, each time at a slightly different
    position. Sightings of one class closer together than merge_radius are one object.
    Objects seen fewer than min_sightings times are dropped at the end.
    """

    def __init__(self, merge_radius=0.05, min_sightings=3):
        self.merge_radius, self.min_sightings = merge_radius, min_sightings
        self._all = []
        self.last_new = None            # when the newest object became certain

    def add(self, object_class, exit_id, x, y, now):
        for s in self._all:
            if s.object_class == object_class and \
                    math.hypot(s.x - x, s.y - y) <= self.merge_radius:
                s.count += 1
                s.x += (x - s.x) / s.count          # running average
                s.y += (y - s.y) / s.count
                s.exit_id = exit_id
                if s.count == self.min_sightings:
                    self.last_new = now
                return
        self._all.append(Sighting(object_class, exit_id, x, y))
        if self.min_sightings <= 1:
            self.last_new = now

    def objects(self):
        """The certain ones, in a fixed order: nearest to the map origin first."""
        return sorted((s for s in self._all if s.count >= self.min_sightings),
                      key=lambda s: (round(math.hypot(s.x, s.y), 2), s.y))

    def finished(self, now, quiet_time, expected=0):
        """True once nothing new has turned up for quiet_time and enough were found."""
        n = len(self.objects())
        return (n > 0 and n >= expected and now - self.last_new >= quiet_time)
