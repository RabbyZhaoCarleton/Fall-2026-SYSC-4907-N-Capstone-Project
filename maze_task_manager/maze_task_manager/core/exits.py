"""Gives the exits their names.

explore_lite finds WHERE the exits are, but not WHICH is exit_A. The names come from
  * labels:    something that has read a bin's sign ("exit_A is near x, y"). Best.
  * the file:  positions written down beforehand (config/exits.yaml).
In both cases the position used for driving is the one explore_lite measured.
"""

import math


class ExitRegistry:
    def __init__(self, known=None, match_radius=0.6):
        self.known = dict(known or {})      # from the file: id -> (x, y)
        self.labels = {}                    # from signs: id -> (x, y)
        self.found = []                     # from explore_lite: [(x, y)]
        self.match_radius = match_radius

    def set_found(self, positions):
        self.found = [(float(x), float(y)) for x, y in positions]

    def add_label(self, exit_id, x, y):
        self.labels[exit_id] = (float(x), float(y))

    def named(self):
        """{exit id: measured position}. Nearest pairs first; no exit gets two names."""
        out, taken = {}, set()
        for source in (self.labels, self.known):
            pairs = sorted((math.dist(p, f), eid, i)
                           for eid, p in source.items() for i, f in enumerate(self.found))
            for d, eid, i in pairs:
                if d <= self.match_radius and eid not in out and i not in taken:
                    out[eid] = self.found[i]
                    taken.add(i)
        return out

    def unnamed(self):
        names = set(self.named().values())
        return [f for f in self.found if f not in names]
