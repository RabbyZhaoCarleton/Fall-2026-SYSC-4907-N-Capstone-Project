"""Maze parameters and their rules (AR3, AR5, AR6, AR7).

Pure Python, no ROS (ANR1). Dimensions are measured between the centrelines
of the outer walls, so width = columns x cell pitch (AR5). The cell pitch is
the corridor width plus the wall thickness (1.4).

Mission features from the project proposal (sections 1.2, 2.3.1, 2.3.4, 2.3.6).
All of them are off by default, so a configuration that does not use them gets
exactly the same mazes, byte for byte, as before they were added:

    entrance_opening   open the outer wall of the start cell: the maze entrance
                       where the robot starts and the objects wait (Figure 1)
    object_classes     one exit per object class, each with a collection bin and
                       a sign; the number of exits must equal the number of
                       classes (2.3.1: "the number of exits equals the number of
                       object categories")
    objects_per_class  how many objects of each class wait at the entrance
    wall_height_max    give every wall its own random height between
                       wall_height and wall_height_max (2.3.6: 25-35 cm walls)
"""

from dataclasses import asdict, dataclass, field, fields

TOLERANCE = 0.001        # m: the pitch must divide the dimensions within 1 mm (AR6)
MIN_WALL_THICKNESS = 0.01
MAX_CELLS = 100          # per side; far beyond any physical maze, keeps generation fast
START_MODES = ('fixed', 'random')

# Proposal 2.3.6: the physical maze. Breaking these only gives a warning, because
# the suite is also used for smaller test mazes and other robots.
PROPOSAL_MIN_CORRIDOR = 0.25                 # m, "at least 25 cm wide at all points"
PROPOSAL_WALL_HEIGHTS = (0.25, 0.35)         # m, "walls 25-35 cm tall"

# Collection bins (proposal 2.3.1, 2.3.6). A bin stands just outside its exit,
# in the out-of-bounds area the robot never enters. It is kept lower than the
# lidar so the 2D scan still sees the exit as an opening (the stack finds exits
# with the lidar, patches/m-explore-ros2/0004); the camera finds the bin instead.
BIN_WIDTH = 0.20          # m, along the exit opening
BIN_DEPTH = 0.15          # m, away from the maze
BIN_HEIGHT = 0.10         # m
BIN_GAP = 0.03            # m, between the outer wall face and the bin
BIN_LIDAR_CLEARANCE = 0.03  # m, bin top at least this far below the lidar
DROP_OFFSET = 0.05        # m, drop point in front of the exit (proposal 2.3.4)

# Objects (proposal 2.3.6: 3D-printed shapes). They wait in the start cell on a
# ring around the robot, so nothing blocks the robot's first move.
OBJECT_SIZE = 0.05        # m, edge / diameter
OBJECT_SPACING = 0.07     # m, centre to centre along the ring
OBJECT_ROBOT_GAP = 0.06   # m, from the cell centre beyond the robot's footprint


def _as_str_list(value):
    """object_classes from YAML: a list of names, or one comma-separated string."""
    if value is None or value == '':
        return []
    if isinstance(value, str):
        value = value.split(',')
    return [str(v).strip() for v in value]


@dataclass
class MazeParams:
    width: float = 5.0             # m, x extent between outer wall centrelines
    length: float = 5.0            # m, y extent between outer wall centrelines
    corridor_width: float = 0.48   # m, clear width between wall faces
    wall_thickness: float = 0.02   # m
    wall_height: float = 0.30      # m (make_maze.py's HEIGHT)
    exits: int = 2
    min_exit_separation: int = 2   # cells, centre to centre along the boundary
    allow_exit_in_start_cell: bool = False
    start: str = 'fixed'           # 'fixed' or 'random'
    start_cell: list = field(default_factory=lambda: [0, 0])  # [column, row]; row 0 is the top
    loop_fraction: float = 0.0     # share of the remaining inner walls removed (AR11)
    # ---- proposal mission features (see the module docstring); all off by default
    entrance_opening: bool = False  # open the start cell's outer wall as the entrance
    object_classes: list = field(default_factory=list)  # e.g. [red_cube, blue_cylinder]
    objects_per_class: int = 1      # objects of each class waiting at the entrance
    wall_height_max: float = 0.0    # m; > wall_height gives each wall a random height

    @property
    def pitch(self):
        return self.corridor_width + self.wall_thickness

    @property
    def varied_wall_heights(self):
        return self.wall_height_max > self.wall_height + 1e-9

    @property
    def object_count(self):
        return len(self.object_classes) * max(self.objects_per_class, 0)

    def object_ring_radius(self, footprint_radius=0.105):
        """Radius of the ring of objects around the robot in the start cell (m).

        Just outside the robot's footprint, but never so far out that an
        object would touch the cell's walls.
        """
        inside = self.corridor_width / 2 - OBJECT_SIZE / 2 - 0.01
        return round(min(footprint_radius + OBJECT_ROBOT_GAP, inside), 4)

    @property
    def columns(self):
        return max(int(round(self.width / self.pitch)), 0) if self.pitch > 0 else 0

    @property
    def rows(self):
        return max(int(round(self.length / self.pitch)), 0) if self.pitch > 0 else 0

    def to_dict(self):
        d = asdict(self)
        d['start_cell'] = list(self.start_cell)
        # Mission fields left at their defaults are omitted, so the metadata and
        # configurations of mazes that do not use them stay exactly as they were.
        for name, default in MISSION_DEFAULTS.items():
            if d[name] == default:
                del d[name]
        return d

    @classmethod
    def from_dict(cls, data):
        known = {f.name for f in fields(cls)}
        unknown = sorted(set(data) - known)
        if unknown:
            raise ValueError(f'unknown maze parameter(s): {", ".join(unknown)}')
        kwargs = dict(data)
        for name in ('width', 'length', 'corridor_width', 'wall_thickness', 'wall_height',
                     'loop_fraction', 'wall_height_max'):
            if name in kwargs:
                kwargs[name] = float(kwargs[name] or 0.0)
        for name in ('exits', 'min_exit_separation', 'objects_per_class'):
            if name in kwargs:
                kwargs[name] = int(kwargs[name])
        if 'start_cell' in kwargs:
            kwargs['start_cell'] = [int(v) for v in kwargs['start_cell']]
        if 'entrance_opening' in kwargs:
            kwargs['entrance_opening'] = _as_bool(kwargs['entrance_opening'])
        if 'object_classes' in kwargs:
            kwargs['object_classes'] = _as_str_list(kwargs['object_classes'])
        return cls(**kwargs)


MISSION_DEFAULTS = {'entrance_opening': False, 'object_classes': [], 'objects_per_class': 1,
                    'wall_height_max': 0.0}


def _as_bool(value):
    if isinstance(value, str):
        return value.strip().lower() in ('true', '1', 'yes', 'on')
    return bool(value)


def divides(length, pitch):
    if pitch <= 0:
        return False
    n = round(length / pitch)
    return n >= 1 and abs(n * pitch - length) <= TOLERANCE


def valid_corridor_widths(width, length, wall_thickness, minimum=0.0, maximum=None):
    """Corridor widths whose pitch divides both dimensions (AR6), widest first."""
    out = []
    if width <= 0 or length <= 0:
        return out
    for n in range(1, MAX_CELLS + 1):
        pitch = width / n
        corridor = pitch - wall_thickness
        if corridor < minimum - 1e-9:
            break
        if maximum is not None and corridor > maximum + 1e-9:
            continue
        if divides(length, pitch) and round(length / pitch) <= MAX_CELLS:
            out.append(round(corridor, 4))
    return out


def nearest_valid(value, candidates):
    if not candidates:
        return []
    return sorted(candidates, key=lambda c: abs(c - value))[:2]


def boundary_segments(columns, rows):
    """Outer-wall segments in clockwise order from the top-left corner.

    Each is (index, side, column, row). The distance between two segments
    along the boundary, in cells, is min(|a - b|, P - |a - b|) with
    P = 2 (columns + rows).
    """
    segs = []
    for c in range(columns):
        segs.append(('top', c, 0))
    for r in range(rows):
        segs.append(('right', columns - 1, r))
    for c in range(columns - 1, -1, -1):
        segs.append(('bottom', c, rows - 1))
    for r in range(rows - 1, -1, -1):
        segs.append(('left', 0, r))
    return [(i, *s) for i, s in enumerate(segs)]


def boundary_distance(a, b, perimeter):
    d = abs(a - b)
    return min(d, perimeter - d)


def allowed_exit_segments(columns, rows, start_cell, allow_in_start):
    segs = boundary_segments(columns, rows)
    if allow_in_start or start_cell is None:
        return segs
    sc, sr = start_cell
    return [s for s in segs if (s[2], s[3]) != (sc, sr)]


def blank_row_conflict(a, b, columns=None):
    """True if exits a and b are the left and right side of the same row.

    make_maze.py drops blank layout lines, so a row with exits on both sides
    and no inner wall would lose its line. Never putting exits on both sides
    of one row rules that out for every maze, and keeps max_exits() exact.
    """
    return {a[1], b[1]} == {'left', 'right'} and a[3] == b[3]


def is_boundary_cell(columns, rows, cell):
    c, r = cell
    return 0 <= c < columns and 0 <= r < rows and (
        c in (0, columns - 1) or r in (0, rows - 1))


def boundary_cells(columns, rows):
    """Every cell touching the outer wall, in a fixed order (row by row)."""
    return [(c, r) for r in range(rows) for c in range(columns)
            if is_boundary_cell(columns, rows, (c, r))]


def entrance_segments(columns, rows, cell):
    """The outer-wall segments of `cell`: where its entrance can be (2 in a corner)."""
    return [s for s in boundary_segments(columns, rows) if (s[2], s[3]) == tuple(cell)]


def _greedy_from(first, allowed, segs, perimeter, separation, columns):
    """Greedy clockwise packing of exits that starts with segment index `first`."""
    chosen = [first]
    for idx in sorted(allowed, key=lambda i: (i - first) % perimeter):
        if idx == first:
            continue
        if ((idx - chosen[-1]) % perimeter >= separation
                and (first - idx) % perimeter >= separation
                and not any(blank_row_conflict(segs[idx], segs[c], columns)
                            for c in chosen)):
            chosen.append(idx)
    return chosen


def max_exits(columns, rows, separation, start_cell=None, allow_in_start=False,
              entrance=False):
    """The most exits that fit with the separation rule (AR3); exact, by trying every start.

    With entrance=True the start cell's outer wall is also open as the entrance,
    and the exits must keep the same separation from it. The entrance can be on
    either outer side of a corner cell and the generator picks one at random, so
    the answer is the worst of those choices: the count that always fits.
    """
    if columns < 1 or rows < 1:
        return 0
    perimeter = 2 * (columns + rows)
    separation = max(int(separation), 1)
    if entrance:
        if start_cell is None or not is_boundary_cell(columns, rows, start_cell):
            return 0
        every = {s[0]: s for s in boundary_segments(columns, rows)}
        allowed = sorted(s[0] for s in allowed_exit_segments(columns, rows, start_cell,
                                                             allow_in_start))
        worst = None
        for ent in entrance_segments(columns, rows, start_cell):
            # The entrance is a fixed "first exit". Greedy from a fixed first
            # element is optimal, so this count is exact for that entrance.
            others = [i for i in allowed if i != ent[0]]
            n = len(_greedy_from(ent[0], others + [ent[0]], every, perimeter,
                                 separation, columns)) - 1
            worst = n if worst is None else min(worst, n)
        return worst or 0
    segs = {s[0]: s for s in allowed_exit_segments(columns, rows, start_cell, allow_in_start)}
    allowed = sorted(segs)
    if not allowed:
        return 0
    best = 0
    # Greedy clockwise from a fixed first exit is optimal on a line; trying every
    # first exit makes it optimal on the closed boundary.
    for first in allowed:
        best = max(best, len(_greedy_from(first, allowed, segs, perimeter, separation,
                                          columns)))
    return best


def validate(params, profile=None):
    """Check maze parameters. Returns (errors, warnings), lists of strings; never raises."""
    errors, warnings = [], []
    p = params
    if p.wall_thickness < MIN_WALL_THICKNESS - 1e-9:
        errors.append(f'Wall thickness {p.wall_thickness:.3f} m is below the minimum '
                      f'{MIN_WALL_THICKNESS:.2f} m.')
    if p.corridor_width <= 0:
        errors.append('Corridor width must be positive.')
    if p.width <= 0 or p.length <= 0:
        errors.append('Width and length must be positive.')
    if errors:
        return errors, warnings
    pitch = p.pitch
    for name, value in (('width', p.width), ('length', p.length)):
        if not divides(value, pitch):
            valid = valid_corridor_widths(p.width, p.length, p.wall_thickness,
                                          minimum=profile.min_corridor_width if profile else 0)
            near = nearest_valid(p.corridor_width, valid)
            hint = (' Nearest valid corridor widths: ' + ', '.join(f'{c:.3f} m' for c in near)
                    if near else ' No corridor width fits these dimensions; change them.')
            errors.append(f'The cell pitch {pitch:.3f} m (corridor {p.corridor_width:.3f} + '
                          f'wall {p.wall_thickness:.3f}) does not divide the {name} '
                          f'{value:.3f} m.{hint}')
            break
    cols, rows = p.columns, p.rows
    if cols > MAX_CELLS or rows > MAX_CELLS:
        errors.append(f'The grid is {cols} x {rows} cells; at most {MAX_CELLS} per side.')
    if profile is not None:
        if p.corridor_width < profile.min_corridor_width - 1e-9:
            errors.append(
                f'Corridors of {p.corridor_width:.3f} m are too narrow for the '
                f'{profile.name} robot: the minimum is {profile.min_corridor_width:.2f} m '
                f'(2 x navigation radius {profile.navigation_radius:.2f} + 2 x costmap '
                f'resolution {profile.costmap_resolution:.2f}).')
        elif p.corridor_width < profile.tested_corridor_width - 1e-9:
            warnings.append(
                f'Corridors of {p.corridor_width:.3f} m are narrower than the '
                f'{profile.tested_corridor_width:.2f} m the {profile.name} stack was tuned on; '
                f'results may reflect a maze the stack was not tuned for.')
        if p.wall_height < profile.min_wall_height - 1e-9:
            errors.append(f'Walls of {p.wall_height:.2f} m are lower than the lidar '
                          f'({profile.lidar_height:.3f} m) + 0.05 m = '
                          f'{profile.min_wall_height:.3f} m.')
    if p.start not in START_MODES:
        errors.append(f'start must be one of {", ".join(START_MODES)}.')
    if p.min_exit_separation < 1:
        errors.append('min_exit_separation must be at least 1 cell.')
    if not 0.0 <= p.loop_fraction <= 1.0:
        errors.append('loop_fraction must be between 0 and 1.')
    _validate_mission(p, profile, errors, warnings)
    if errors:
        return errors, warnings
    if p.start == 'fixed':
        sc, sr = p.start_cell
        if not (0 <= sc < cols and 0 <= sr < rows):
            errors.append(f'Start cell {p.start_cell} is outside the {cols} x {rows} grid.')
            return errors, warnings
        start = (sc, sr)
        if p.entrance_opening and not is_boundary_cell(cols, rows, start):
            errors.append(f'With entrance_opening the start cell must touch the outer wall '
                          f'(the entrance is in its outer wall); {p.start_cell} is inside '
                          f'the {cols} x {rows} grid.')
            return errors, warnings
    else:
        start = None
    limit = exit_limit(p)
    if p.exits < 1:
        errors.append('A maze needs at least 1 exit.')
    elif p.exits > limit:
        also = ' and from the entrance' if p.entrance_opening else ''
        errors.append(f'{p.exits} exits do not fit a {cols} x {rows} grid with exits at least '
                      f'{p.min_exit_separation} cells apart{also}: at most {limit}.')
    return errors, warnings


def exit_limit(params):
    """The most exits these parameters always fit (what validate() checks against).

    A random start can be any cell (any boundary cell with an entrance), so the
    worst cell decides. Without an entrance that is a corner, as before. With an
    entrance every boundary cell is tried on grids of normal size; on very large
    grids only the corner is, and generate_checked() moves on to the next seed in
    the rare case a start leaves too little room.
    """
    p = params
    cols, rows = p.columns, p.rows
    if p.start == 'fixed':
        return max_exits(cols, rows, p.min_exit_separation, tuple(p.start_cell),
                         p.allow_exit_in_start_cell, p.entrance_opening)
    if not p.entrance_opening:
        return max_exits(cols, rows, p.min_exit_separation, (0, 0),
                         p.allow_exit_in_start_cell)
    cells = boundary_cells(cols, rows) if 2 * (cols + rows) <= 120 else [(0, 0)]
    return min(max_exits(cols, rows, p.min_exit_separation, cell,
                         p.allow_exit_in_start_cell, True) for cell in cells)


def _validate_mission(p, profile, errors, warnings):
    """Rules for the proposal's mission features and the proposal's physical maze."""
    # Proposal 2.3.6: the physical maze (warnings: smaller test mazes are fine too).
    if p.corridor_width < PROPOSAL_MIN_CORRIDOR - 1e-9:
        warnings.append(f'Corridors of {p.corridor_width:.3f} m are narrower than the '
                        f'{PROPOSAL_MIN_CORRIDOR:.2f} m minimum of the physical maze '
                        f'(proposal 2.3.6).')
    low, high = PROPOSAL_WALL_HEIGHTS
    top = p.wall_height_max if p.varied_wall_heights else p.wall_height
    if p.wall_height < low - 1e-9 or top > high + 1e-9:
        warnings.append(f'Walls of {p.wall_height:.2f}-{top:.2f} m are outside the '
                        f'{low:.2f}-{high:.2f} m of the physical maze (proposal 2.3.6).')
    # Random wall heights
    if p.wall_height_max < 0 or (0 < p.wall_height_max < p.wall_height - 1e-9):
        errors.append(f'wall_height_max ({p.wall_height_max:.2f} m) must be 0 (all walls '
                      f'{p.wall_height:.2f} m) or at least wall_height.')
    # Object classes, exits and bins (proposal 2.3.1, 2.3.3)
    classes = p.object_classes
    if not classes:
        return
    if any(not c for c in classes):
        errors.append('object_classes has an empty name.')
    if len(set(classes)) != len(classes):
        errors.append('object_classes has a repeated name; each class has its own exit.')
    if p.exits != len(classes):
        errors.append(f'With object_classes, exits must equal the number of classes '
                      f'(proposal 2.3.1: one exit per object category): {len(classes)} '
                      f'classes but exits is {p.exits}.')
    if p.objects_per_class < 0:
        errors.append('objects_per_class cannot be negative.')
    footprint = profile.footprint_radius if profile is not None else 0.105
    radius = p.object_ring_radius(footprint)
    if p.object_count and radius < footprint + OBJECT_SIZE / 2:
        errors.append(f'The objects do not fit around the robot in a {p.corridor_width:.2f} m '
                      f'start cell; use wider corridors or objects_per_class: 0.')
    else:
        room = int(2 * 3.141592653589793 * radius / OBJECT_SPACING)
        if p.object_count > room:
            errors.append(f'{p.object_count} objects do not fit in the start cell: at most '
                          f'{room} ({len(classes)} classes x objects_per_class).')
    if profile is not None and BIN_HEIGHT > profile.lidar_height - BIN_LIDAR_CLEARANCE + 1e-9:
        errors.append(f'Bins are {BIN_HEIGHT:.2f} m tall, which the {profile.name} lidar at '
                      f'{profile.lidar_height:.3f} m would see, closing the exits in the scan.')
