from maze_recovery.corner_pad import PadParams, corner_pad, pad_centre
from maze_recovery.known_space import Grid

RES = 0.05


def grid(rows):
    """Grid from strings, top row last in y: '.' free, '#' wall, '?' unknown."""
    values = {'.': 0, '#': 100, '?': -1}
    data = [values[ch] for row in reversed(rows) for ch in row]
    return Grid(0.0, 0.0, RES, len(rows[0]), len(rows), data)


def at(col, row, rows):
    """Centre of the cell at (col, row) counted from the top-left of `rows`."""
    return (col + 0.5) * RES, (len(rows) - 1 - row + 0.5) * RES


def open_area(width=30, height=30):
    return ['.' * width for _ in range(height)]


def put(rows, col, row, ch='#'):
    rows[row] = rows[row][:col] + ch + rows[row][col + 1:]


def wall_end_map():
    """A 2-cell-thick wall from the left edge to column 14, rows 15-16."""
    rows = open_area()
    for c in range(15):
        put(rows, c, 15)
        put(rows, c, 16)
    return rows


def test_pads_a_wall_end_on_the_robots_side():
    rows = wall_end_map()
    # robot up and to the right of the end, inside its inflated zone
    pad, why = corner_pad(grid(rows), *at(16, 13, rows))
    assert why is None
    assert pad is not None
    g = grid(rows)
    # diagonally beside the end cell (14, 15), towards the robot
    assert g.cell(*at(15, 14, rows)) == pad


def test_pads_the_outside_of_an_l_corner():
    rows = wall_end_map()
    for r in range(17, 30):   # a wall running down from the end
        put(rows, 13, r)
        put(rows, 14, r)
    pad, why = corner_pad(grid(rows), *at(16, 13, rows))
    assert why is None and pad is not None


def test_never_pads_a_straight_wall():
    rows = open_area()
    for c in range(30):
        put(rows, c, 15)
        put(rows, c, 16)
    pad, why = corner_pad(grid(rows), *at(15, 12, rows))
    assert pad is None
    assert 'not a wall end' in why


def test_nothing_near():
    rows = wall_end_map()
    pad, why = corner_pad(grid(rows), *at(25, 3, rows))
    assert pad is None and 'no wall' in why


def test_never_cuts_off_a_corridor():
    rows = wall_end_map()
    # A wall all along 0.40 m (centre to centre) across from the wall with the
    # end: at 0.18 m inflation that leaves a one-cell lane along row 11, which
    # turns down past the end. The pad would close the lane at the turn.
    for c in range(30):
        put(rows, c, 7)
    pad, why = corner_pad(grid(rows), *at(16, 13, rows))
    assert pad is None
    assert 'cut off' in why
    # with less inflation the gap stays open with the pad
    pad, why = corner_pad(grid(rows), *at(16, 13, rows), PadParams(inflation=0.08))
    assert pad is not None


def test_a_second_pad_goes_further_out():
    rows = wall_end_map()
    g = grid(rows)
    first, _ = corner_pad(g, *at(16, 13, rows))
    second, why = corner_pad(g, *at(16, 13, rows), extra={first})
    assert why is None
    assert second != first
    x1, y1 = pad_centre(g, first)
    x2, y2 = pad_centre(g, second)
    rx, ry = at(16, 13, rows)
    assert (x2 - rx) ** 2 + (y2 - ry) ** 2 < (x1 - rx) ** 2 + (y1 - ry) ** 2


def test_offset_is_in_metres():
    rows = wall_end_map()
    values = {'.': 0, '#': 100, '?': -1}
    data = [values[ch] for row in reversed(rows) for ch in row]
    fine = Grid(0.0, 0.0, 0.03, len(rows[0]), len(rows), data)
    end = (14, len(rows) - 1 - 15)        # the end cell, grid coordinates
    # robot straight out from the end, along the wall's line
    x, y = (end[0] + 4.5) * 0.03, (end[1] + 0.5) * 0.03
    pad, why = corner_pad(fine, x, y)
    assert why is None
    assert pad == (end[0] + 2, end[1])    # 0.05 m is about 2 cells of 3 cm
