"""Regression tests for fixed-path departure scheduling."""

from examples.SpotWeldCell.benchmark_abb_yield_timing import earliest_tick


def test_nonmonotone_departures_and_stationary_tail():
    # First offset hits after the passing arm stops. Offset 2 is blocked again.
    blocked = {(0, 4), (2, 0)}
    def clear(delay, lo, hi):
        return all((delay, i) not in blocked for i in range(lo, hi))

    assert earliest_tick(5, 3, clear) == 1


def test_departure_extremes():
    assert earliest_tick(3, 5, lambda *args: True) == 0
    assert earliest_tick(3, 5, lambda *args: False) is None
