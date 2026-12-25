"""Believes a classification only after several equal frames (proposal 2.3.3, step 4)."""

import math


class Track:
    def __init__(self, detection, now):
        self.detection = detection
        self.count = 1              # consecutive frames with this class
        self.missed = 0
        self.confirmed = False
        self.since = now

    def confidence(self, needed):
        """0 to 1: how far the count is, lowered if the outline is ragged."""
        return min(1.0, self.count / needed) * min(1.0, self.detection.solidity)


class Tracker:
    """Follows every object from frame to frame.

    The class must be the same in `needed` consecutive frames. One frame that disagrees or
    misses the object starts the count again; a confirmed object survives up to `needed`
    missed frames, so a flicker doesn't make it disappear.
    """

    def __init__(self, needed=5, timeout=3.0, max_step=0.06):
        self.needed, self.timeout = needed, timeout
        self.max_step = max_step        # how far an object may move between frames, share of width
        self.tracks = []

    def update(self, detections, image_width, now):
        limit = self.max_step * image_width
        free = [d for d in detections if d.object_class]
        for t in self.tracks:
            near = [d for d in free if _distance(d, t.detection) <= max(limit, d.bbox[2] / 2)]
            if not near:
                t.missed += 1
                if not t.confirmed:
                    t.count = 0
                continue
            d = min(near, key=lambda d: _distance(d, t.detection))
            free.remove(d)
            if d.object_class == t.detection.object_class:
                t.count += 1
            else:
                t.count, t.confirmed = 1, False
            t.detection, t.missed = d, 0
            t.confirmed = t.confirmed or t.count >= self.needed
        self.tracks = [t for t in self.tracks if t.missed <= self.needed]
        self.tracks += [Track(d, now) for d in free]
        return self.tracks

    def target(self):
        """The object to act on: the largest (nearest) one, confirmed ones first."""
        seen = [t for t in self.tracks if t.missed == 0]
        return max(seen, key=lambda t: (t.confirmed, t.detection.area), default=None)

    def timed_out(self, now):
        """True if something has been visible for `timeout` s and nothing could be confirmed:
        the camera should look from somewhere else."""
        return (bool(self.tracks) and not any(t.confirmed for t in self.tracks)
                and now - min(t.since for t in self.tracks) > self.timeout)


def _distance(a, b):
    ax, ay = a.bbox[0] + a.bbox[2] / 2, a.bbox[1] + a.bbox[3] / 2
    bx, by = b.bbox[0] + b.bbox[2] / 2, b.bbox[1] + b.bbox[3] / 2
    return math.hypot(ax - bx, ay - by)
