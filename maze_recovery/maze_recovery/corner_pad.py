"""Padding a wall end the robot got stuck at. No ROS imports.

Nav2 plans as close to a wall end as the global costmap allows (robot_radius,
0.18 m), and DWB runs a few centimetres inside the plan at a turn. That can
put the robot's centre inside the wall end's inflated zone, where the planner
fails with START_OCCUPIED (205). The stuck recovery backs it up and re-centres
it, but the map, the goal and so the plan are the same as before, and the robot
cut the same corner again: three times at one wall end in run
2026-12-10_22-40-00, until the recovery gave up.

A pad is one extra obstacle cell about `offset` (5 cm) out from that wall end,
on the side the robot got stuck on, marked through the same costmap layer as
the virtual walls. The next plan then rounds the wall end that much wider.

It is only placed:
- at a wall end, or the outside of a corner where two walls meet; never
  beside a straight wall, where it would narrow the whole corridor;
- where it cuts nothing off: on the map inflated the way the global costmap
  inflates it (robot_radius), every pair of open cells around it that were
  connected must still be. In the 0.5 m maze the lane left beside Hector's
  10 cm thick walls is only 1-2 cells wide.
"""

from collections import deque
from dataclasses import dataclass
import math


@dataclass
class PadParams:
    search: float = 0.25       # m; the wall end must be this near the robot's centre
    offset: float = 0.05       # m; how far out from the wall end (whole cells, at least one)
    inflation: float = 0.18    # m; the global costmap's robot_radius
    window: float = 0.6        # m; half-size of the square checked for cut-off cells
    occupied: int = 65         # map values from this up are walls (map_server's 0.65)
    end_extent: float = 0.10   # m; wall further than this to both sides: not an end
    end_radius: float = 0.30   # m; wall cells within this of the end are looked at
    end_depth: float = 0.05    # m; ...and no further than this beyond it from the robot


def corner_pad(grid, x, y, params=None, extra=()):
    """Where to pad the wall end the robot at (x, y) is stuck at.

    grid is a known_space.Grid (the SLAM map); extra are cells (column, row)
    already padded, treated as walls. Returns ((column, row), None), or
    (None, reason) when there is nothing to pad.
    """
    p = params or PadParams()
    res = grid.resolution
    robot = grid.cell(x, y)
    if robot is None:
        return None, 'the robot is off the map'
    extra = set(extra)

    def wall(c):
        if c in extra:
            return True
        cx, cy = c
        if not (0 <= cx < grid.width and 0 <= cy < grid.height):
            return False
        return grid.data[cy * grid.width + cx] >= p.occupied

    def centre(c):
        return grid.origin_x + (c[0] + 0.5) * res, grid.origin_y + (c[1] + 0.5) * res

    # the nearest wall cell
    r = int(math.ceil(p.search / res))
    best, best_d = None, None
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            c = (robot[0] + dx, robot[1] + dy)
            if not wall(c):
                continue
            cx, cy = centre(c)
            d = math.hypot(cx - x, cy - y)
            if d <= p.search and (best is None or d < best_d):
                best, best_d = c, d
    if best is None:
        return None, f'no wall within {p.search:.2f} m'

    # A wall end: the wall cells about as near the robot as the nearest one
    # (in the robot's direction) lie to one side of it only. Beside a straight
    # wall they run off to both sides; the arms of a convex corner (an L where
    # two walls meet, as at the stuck spot in run 2026-12-10_22-40-00) recede
    # from the robot instead.
    bx, by = centre(best)
    ux, uy = x - bx, y - by
    n = math.hypot(ux, uy)
    if n < 1e-9:
        return None, 'the robot is on a wall cell'
    ux, uy = ux / n, uy / n
    vx, vy = -uy, ux
    k = int(math.ceil(p.end_radius / res))
    lo = hi = 0.0
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            c = (best[0] + dx, best[1] + dy)
            if (dx * dx + dy * dy) * res * res > p.end_radius ** 2 or not wall(c):
                continue
            if (dx * ux + dy * uy) * res < -p.end_depth:
                continue  # further from the robot than the nearest cell
            s = (dx * vx + dy * vy) * res
            lo, hi = min(lo, s), max(hi, s)
    if lo < -p.end_extent and hi > p.end_extent:
        return None, 'the nearest wall is not a wall end'

    # about `offset` from the wall end towards the robot, in whole cells
    step = max(p.offset, res) / res
    dx, dy = round(ux * step), round(uy * step)
    if dx == 0 and dy == 0:
        dx, dy = (round(math.copysign(1, ux)), 0) if abs(ux) >= abs(uy) else \
            (0, round(math.copysign(1, uy)))
    pad = (best[0] + dx, best[1] + dy)
    if pad == best or wall(pad):
        return None, 'the cell beside the wall end is already a wall'

    # it must cut nothing off: compare the open cells' connections around it
    w = int(math.ceil(p.window / res))
    x0, y0 = pad[0] - w, pad[1] - w
    size = 2 * w + 1
    before = _open_cells(wall, x0, y0, size, res, p.inflation, ())
    after = _open_cells(wall, x0, y0, size, res, p.inflation, (pad,))
    if not _keeps_connections(before, after, size):
        return None, 'padding it would cut off part of the corridor'
    return pad, None


def pad_centre(grid, cell):
    """The map-frame centre of a pad cell."""
    return (grid.origin_x + (cell[0] + 0.5) * grid.resolution,
            grid.origin_y + (cell[1] + 0.5) * grid.resolution)


def _open_cells(wall, x0, y0, size, res, inflation, extra):
    """Window cells clear of every wall (and of `extra`) by more than `inflation`."""
    r = int(math.ceil(inflation / res))
    near = [(dx, dy) for dy in range(-r, r + 1) for dx in range(-r, r + 1)
            if (dx * dx + dy * dy) * res * res <= inflation * inflation + 1e-12]
    walls = {(x0 + i - r, y0 + j - r) for j in range(size + 2 * r)
             for i in range(size + 2 * r) if wall((x0 + i - r, y0 + j - r))}
    walls |= set(extra)
    blocked = set()
    for (wx, wy) in walls:
        for dx, dy in near:
            blocked.add((wx + dx - x0, wy + dy - y0))
    return [[(i, j) not in blocked for i in range(size)] for j in range(size)]


def _components(open_, size):
    label = [[-1] * size for _ in range(size)]
    n = 0
    for j in range(size):
        for i in range(size):
            if not open_[j][i] or label[j][i] >= 0:
                continue
            label[j][i] = n
            queue = deque([(i, j)])
            while queue:
                a, b = queue.popleft()
                for da, db in ((1, 0), (-1, 0), (0, 1), (0, -1),
                               (1, 1), (1, -1), (-1, 1), (-1, -1)):
                    c, d = a + da, b + db
                    if 0 <= c < size and 0 <= d < size and open_[d][c] and label[d][c] < 0:
                        label[d][c] = n
                        queue.append((c, d))
            n += 1
    return label


def _keeps_connections(before, after, size):
    """True if open cells on the window's edge that were connected still are.

    The pad only changes cells within the inflation of it, well inside the
    window, so the edge cells stay open; if two of them lose their connection,
    the pad has cut the corridor between them.
    """
    lb, la = _components(before, size), _components(after, size)
    edge = [(i, j) for j in range(size) for i in range(size)
            if (i in (0, size - 1) or j in (0, size - 1)) and before[j][i]]
    seen = {}
    for i, j in edge:
        if not after[j][i]:
            return False
        b, a = lb[j][i], la[j][i]
        if seen.setdefault(b, a) != a:
            return False
    return True
