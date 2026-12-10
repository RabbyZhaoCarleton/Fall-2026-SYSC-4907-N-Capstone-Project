"""Where the robot hit something, and the virtual wall that keeps Nav2 away
from it. No ROS imports; everything is in the map frame unless noted.
"""

from dataclasses import dataclass
import math


def contact_point(x, y, yaw, direction, half_length, half_width):
    """The point of the robot's outline that leads in the travel direction.

    direction is a unit vector in the base frame. Returns (cx, cy, heading),
    heading being the travel direction in the map frame.
    """
    ux, uy = direction
    # distance from the centre to the outline along u
    reach = min(half_length / abs(ux) if abs(ux) > 1e-9 else math.inf,
                half_width / abs(uy) if abs(uy) > 1e-9 else math.inf)
    heading = yaw + math.atan2(uy, ux)
    return x + reach * math.cos(heading), y + reach * math.sin(heading), heading


@dataclass
class GridParams:
    snap: bool = True
    cell_size: float = 0.5
    origin_x: float = 0.25        # a cell corner, in the map frame
    origin_y: float = 0.25
    snap_angle: float = math.radians(30.0)  # travel this close to a grid axis is snapped
    snap_distance: float = 0.15   # contact this close to a cell edge goes on the edge


def wall_segment(cx, cy, heading, length, grid=None):
    """A wall `length` long across the travel direction at the contact point.

    With grid snapping, travel close to a grid axis puts the wall along the
    cell edge it hit (or across the cell at the contact, if it hit nothing near
    an edge), spanning the lane the robot was in. Returns ((x1, y1), (x2, y2)).
    """
    if grid is not None and grid.snap:
        quarter = round(heading / (math.pi / 2))
        if abs(_angle_diff(heading, quarter * math.pi / 2)) <= grid.snap_angle:
            along_x = quarter % 2 == 0
            c_along, c_across = (cx, cy) if along_x else (cy, cx)
            o_along, o_across = ((grid.origin_x, grid.origin_y) if along_x
                                 else (grid.origin_y, grid.origin_x))
            edge = o_along + round((c_along - o_along) / grid.cell_size) * grid.cell_size
            line = edge if abs(edge - c_along) <= grid.snap_distance else c_along
            lane = o_across + (math.floor((c_across - o_across) / grid.cell_size) + 0.5) * grid.cell_size
            a, b = lane - length / 2, lane + length / 2
            if along_x:
                return (line, a), (line, b)
            return (a, line), (b, line)
    px, py = -math.sin(heading), math.cos(heading)
    h = length / 2
    return (cx - h * px, cy - h * py), (cx + h * px, cy + h * py)


def segment_points(segment, spacing):
    (x1, y1), (x2, y2) = segment
    n = max(1, int(math.ceil(math.hypot(x2 - x1, y2 - y1) / spacing)))
    return [(x1 + (x2 - x1) * i / n, y1 + (y2 - y1) * i / n) for i in range(n + 1)]


def _angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))
