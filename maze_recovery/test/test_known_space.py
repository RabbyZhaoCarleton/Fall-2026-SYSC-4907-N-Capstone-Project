from maze_recovery.known_space import Grid, UnknownWatch, mask_has_exits, on_known_ground


def grid(rows):
    """Grid from strings, top row last in y: '.' free, '#' wall, '?' unknown."""
    values = {'.': 0, '#': 100, '?': -1}
    data = [values[ch] for row in reversed(rows) for ch in row]
    return Grid(0.0, 0.0, 0.1, len(rows[0]), len(rows), data)


def test_value_and_off_grid():
    g = grid(['??..',
              '....'])
    assert g.value(0.05, 0.05) == 0
    assert g.value(0.05, 0.15) == -1
    assert g.value(-0.1, 0.05) == -1
    assert g.value(5.0, 0.05) == -1


def test_on_known_ground_needs_the_margin_mapped():
    g = grid(['?....',
              '.....',
              '.....'])
    assert on_known_ground(g, 0.25, 0.15)
    assert on_known_ground(g, 0.15, 0.15, margin=0.0)
    assert not on_known_ground(g, 0.05, 0.15, margin=0.1)  # unknown cell right above
    assert on_known_ground(g, 0.35, 0.15, margin=0.1)
    assert not on_known_ground(g, 0.05, 0.25)
    assert not on_known_ground(g, -1.0, 0.0)


def test_margin_is_round():
    g = grid(['?...',
              '....',
              '....'])
    # (0, 2) is diagonal to (1, 1): 0.141 m away, outside a 0.1 m margin
    assert on_known_ground(g, 0.15, 0.15, margin=0.1)
    assert not on_known_ground(g, 0.15, 0.15, margin=0.15)


def test_walls_count_as_known():
    g = grid(['###',
              '#.#',
              '###'])
    assert on_known_ground(g, 0.15, 0.15, margin=0.1)


def test_mask_has_exits():
    assert not mask_has_exits([-1, -1, 0])
    assert mask_has_exits([-1, 100, -1])


def test_unknown_watch_needs_it_to_last():
    w = UnknownWatch(1.5)
    assert not w.update(0.0, True)
    assert not w.update(1.0, True)
    assert w.update(1.5, True)
    assert not w.update(1.6, False)   # back on mapped ground: starts over
    assert not w.update(2.0, True)
    assert not w.update(3.0, True)
    assert w.update(3.5, True)
    assert w.duration(3.5) == 1.5
