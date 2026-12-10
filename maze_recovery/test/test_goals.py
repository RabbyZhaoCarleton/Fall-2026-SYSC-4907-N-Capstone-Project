from maze_recovery.goals import ABORTED, CANCELED, SUCCEEDED, GoalFailureCounter


def test_two_failures_in_a_row_trigger():
    c = GoalFailureCounter(2)
    assert not c.record(ABORTED, 205)
    assert c.record(ABORTED, 205)
    assert c.failures == 0  # starts over after triggering


def test_success_resets_the_count():
    c = GoalFailureCounter(2)
    c.record(ABORTED, 205)
    c.record(SUCCEEDED)
    assert not c.record(ABORTED, 104)


def test_preemption_and_cancel_neither_count_nor_reset():
    c = GoalFailureCounter(2)
    c.record(ABORTED, 205)
    assert not c.record(ABORTED, 0)      # replaced by a newer goal
    assert not c.record(CANCELED)
    assert c.record(ABORTED, None)       # error code unreadable: counts


def test_zero_disables():
    c = GoalFailureCounter(0)
    assert not any(c.record(ABORTED, 205) for _ in range(5))


def test_each_goal_end_is_seen_once():
    c = GoalFailureCounter(2)
    assert c.is_new_end(b'a', ABORTED)
    assert not c.is_new_end(b'a', ABORTED)  # repeated in later status arrays
    assert not c.is_new_end(b'b', 2)        # still executing
    assert c.is_new_end(b'b', SUCCEEDED)


def test_goal_side_errors_neither_count_nor_reset():
    c = GoalFailureCounter(2, ignored_codes=(204, 206, 208))
    c.record(ABORTED, 205)
    assert not c.record(ABORTED, 208)   # that frontier has no path: not stuck
    assert c.failures == 1
    assert c.record(ABORTED, 205)
