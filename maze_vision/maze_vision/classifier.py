"""Finds and classifies the objects in one camera frame (proposal 2.3.3). No ROS here.

The stages, in the proposal's order:
    1. pre-processing   resize, Gaussian blur, BGR -> HSV
    2. segmentation     one mask per colour, cleaned with opening and closing
    3. features         outline, shape (corners), size in cm (from the distance)
    4. classification   colour + shape + size -> class -> exit, from config/objects.yaml
Whether a result can be believed is decided over several frames, in tracker.py.
"""

import math
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class ObjectClass:
    name: str
    exit_id: str
    color: str
    shapes: list                # accepted shapes; empty = any
    size_cm: tuple = (0.0, 1e9)


@dataclass
class Settings:
    colors: dict                # name -> [(low, high), ...] HSV ranges, OpenCV scale
    classes: list
    process_width: int = 640
    blur: int = 3
    morph: int = 3
    min_area: float = 0.0008    # smallest outline, as a share of the image
    min_solidity: float = 0.85  # outline area / area of its convex hull

    @classmethod
    def from_dict(cls, d):
        colors = {}
        for name, ranges in d['colors'].items():
            colors[name] = [(np.array(r['low'], np.uint8), np.array(r['high'], np.uint8))
                            for r in ranges]
        classes = []
        for name, c in d['classes'].items():
            if c['color'] not in colors:
                raise ValueError(f'Class {name} uses the unknown color {c["color"]!r}')
            unknown = set(c.get('shapes', [])) - set(SHAPES)
            if unknown:
                raise ValueError(f'Class {name}: unknown shapes {sorted(unknown)}, use {SHAPES}')
            classes.append(ObjectClass(name, c['exit'], c['color'], list(c.get('shapes', [])),
                                       tuple(c.get('size_cm', (0.0, 1e9)))))
        return cls(colors, classes, **d.get('processing', {}))


SHAPES = ['triangle', 'square', 'rectangle', 'polygon', 'round']


@dataclass
class Detection:
    """One object in one frame. Pixels are those of the full-size image."""
    object_class: str           # '' if the color matches but shape or size fits no class
    exit_id: str
    color: str
    shape: str
    size_cm: float
    bbox: tuple                 # x, y, width, height
    contour: list               # [[x, y], ...]
    area: float                 # share of the image
    solidity: float
    x: float = math.nan         # on the floor, base frame, m
    y: float = math.nan
    reason: str = field(default='')     # why object_class is empty


def squeeze(hull, sides):
    """Replace a convex outline by one with fewer straight sides that still contains it.

    Repeatedly drops the edge whose removal (stretching its two neighbours until they
    meet) adds the least area. Returns how much larger the result is, as a share: about 0
    if the outline really has that few sides.
    """
    p = [(float(x), float(y)) for x, y in hull[:, 0, :]]
    area = cv2.contourArea(hull)
    while len(p) > sides:
        n, best = len(p), None
        for i in range(n):
            a, b, c, d = p[i - 1], p[i], p[(i + 1) % n], p[(i + 2) % n]
            ux, uy, vx, vy = b[0] - a[0], b[1] - a[1], c[0] - d[0], c[1] - d[1]
            det = ux * vy - uy * vx
            if abs(det) < 1e-9:
                continue                        # parallel neighbours never meet
            ex, ey = c[0] - b[0], c[1] - b[1]
            t, k = (ex * vy - ey * vx) / det, (ex * uy - ey * ux) / det
            if t < 0 or k < 0:
                continue                        # they meet on the wrong side
            q = (b[0] + t * ux, b[1] + t * uy)
            added = abs(ex * (q[1] - b[1]) - ey * (q[0] - b[0])) / 2.0
            if best is None or added < best[0]:
                best = (added, i, q)
        if best is None:
            return math.inf
        _, i, q = best
        p[i] = q
        p.pop((i + 1) % n)
    return cv2.contourArea(np.array(p, np.float32)) / area - 1.0


# Extra area of a six-sided outline. Straight-edged objects seen by the camera have at most
# six sides, so they fit almost perfectly; a cylinder's curved ends don't. Between the two
# limits the picture is too coarse to tell.
ANGULAR_BELOW, ROUND_ABOVE = 0.014, 0.022


def shape_of(contour):
    """(shape, sure) of an outline. sure = False: could be round or straight-edged.

    A cube seen from above at an angle shows 4 to 6 corners, not always 4, because its top
    and two sides are visible.
    """
    hull = cv2.convexHull(contour)
    roundness = squeeze(hull, 6)
    sure = not ANGULAR_BELOW < roundness < ROUND_ABOVE
    if roundness >= (ANGULAR_BELOW + ROUND_ABOVE) / 2:
        return 'round', sure
    if squeeze(hull, 3) < 0.10:
        return 'triangle', sure
    if squeeze(hull, 4) < 0.03:
        (_, (w, h), _) = cv2.minAreaRect(hull)
        return ('square' if max(w, h) < 1.25 * min(w, h) else 'rectangle'), sure
    return 'polygon', sure


class Classifier:
    def __init__(self, settings, camera=None):
        self.settings = settings
        self.camera = camera        # geometry.Camera; None: no sizes or positions

    def detect(self, bgr):
        """All objects in the frame, largest first."""
        s = self.settings
        full_h, full_w = bgr.shape[:2]
        scale = min(1.0, s.process_width / full_w)
        small = bgr if scale == 1.0 else cv2.resize(bgr, None, fx=scale, fy=scale,
                                                    interpolation=cv2.INTER_AREA)
        h, w = small.shape[:2]
        hsv = cv2.cvtColor(cv2.GaussianBlur(small, (s.blur, s.blur), 0), cv2.COLOR_BGR2HSV)
        camera = self.camera.scaled(w, h) if self.camera else None
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (s.morph, s.morph))

        found = []
        for color, ranges in s.colors.items():
            mask = np.zeros((h, w), np.uint8)
            for low, high in ranges:        # red needs two: its hue wraps around 0 / 180
                mask |= cv2.inRange(hsv, low, high)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)       # remove specks
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)      # fill small holes
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                d = self._describe(c, color, w, h, 1.0 / scale, camera)
                if d:
                    found.append(d)
        return sorted(found, key=lambda d: -d.area)

    def _describe(self, contour, color, w, h, up, camera):
        s = self.settings
        area = cv2.contourArea(contour)
        if area < s.min_area * w * h:
            return None                                     # noise
        bx, by, bw, bh = cv2.boundingRect(contour)
        if bx <= 1 or by <= 1 or bx + bw >= w - 1 or by + bh >= h - 1:
            return None                                     # cut off: size and shape are wrong
        solidity = area / max(1.0, cv2.contourArea(cv2.convexHull(contour)))

        size_cm, x, y = math.nan, math.nan, math.nan
        if camera:
            # The lowest point of the outline is where the object touches the floor.
            low = contour[contour[:, 0, 1] >= by + bh - 3][:, 0, 0]
            spot = camera.floor_point(float(low.mean()), by + bh)
            if spot is None:
                return None                                 # above the horizon: not on the floor
            depth = spot[2]
            size = bw * depth / camera.fx
            size_cm = 100.0 * size
            # The touching point is the object's near edge; its centre is half a size further.
            middle = camera.floor_point(bx + bw / 2.0, by + bh)
            dx, dy = middle[0] - camera.x, middle[1] - camera.y
            dist = math.hypot(dx, dy)
            x = camera.x + dx * (dist + size / 2.0) / dist
            y = camera.y + dy * (dist + size / 2.0) / dist

        shape, sure = shape_of(contour)
        name, exit_id, reason = self._classify(color, shape, sure, size_cm, solidity)
        outline = cv2.approxPolyDP(contour, 1.0, True)[:, 0, :] * up
        return Detection(name, exit_id, color, shape, size_cm,
                         tuple(int(round(v * up)) for v in (bx, by, bw, bh)),
                         [[int(round(px)), int(round(py))] for px, py in outline],
                         area / (w * h), solidity, x, y, reason)

    def _classify(self, color, shape, sure, size_cm, solidity):
        """Lookup table: colour, then shape, then size.

        An unsure shape is accepted only if the colour belongs to a single class: then the
        colour already decides. If two classes share a colour, the shape has to be sure.
        """
        if solidity < self.settings.min_solidity:
            return '', '', 'outline not solid (two objects touching?)'
        same_color = [c for c in self.settings.classes if c.color == color]
        reason = f'no class is {color}'
        for c in same_color:
            if c.shapes and (shape not in c.shapes or not sure) \
                    and (sure or len(same_color) > 1):
                reason = f'{color} but {shape}' + ('' if sure else ' (unsure)')
            elif not math.isnan(size_cm) and not c.size_cm[0] <= size_cm <= c.size_cm[1]:
                reason = f'{color} {shape} but {size_cm:.1f} cm'
            else:
                return c.name, c.exit_id, ''
        return '', '', reason
