import pytest

from examples.MultiArmCell.__main__ import run_simulation, simulate
from examples.MultiArmCell.articulated import arm_reservations


@pytest.mark.parametrize("crossing_duration", (2.0, 4.0))
def test_waiting_arm_starts_only_after_the_conflicting_segment_is_released(crossing_duration):
    trace = simulate(True, crossing_duration)
    assert trace == (
        (0, "start", "A", 0),
        (crossing_duration, "passed", "A", 1),
        (crossing_duration, "start", "B", 0),
        (crossing_duration + 2, "passed", "B", 1),
        (crossing_duration + 3, "passed", "A", 2),
    )


def test_whole_route_reservation_requires_waiting_for_arm_a_to_finish():
    trace = simulate(False)
    assert trace[2:] == (
        (5, "passed", "A", 2),
        (5, "start", "B", 0),
        (7, "passed", "B", 1),
    )


def test_articulated_arm_starts_after_the_overlapping_obb_sweep_is_released():
    sweeps, parked = arm_reservations()
    shared = sweeps["B"][0]
    assert shared.intersects(sweeps["A"][0])
    assert not shared.intersects(sweeps["A"][1])
    assert not shared.intersects(parked["A"][-1])

    assert (4, "start", "B", 0) in simulate(True, 4, articulated=True)
    assert (7, "start", "B", 0) in simulate(False, 4, articulated=True)


@pytest.mark.parametrize("crossing_duration", (2.0, 4.0))
def test_profile_sensor_reports_boundaries_and_releases_at_clearance(crossing_duration):
    profile = run_simulation(True, crossing_duration, articulated=True, profile_reports=True)
    assert profile.report_count == 10
    assert sum(event == "phase" for _, event, _, _ in profile.trace) == 6
    clearance = next(t for t, event, arm, _ in profile.trace if (event, arm) == ("clearance", "A"))
    start = next(t for t, event, arm, _ in profile.trace if (event, arm) == ("start", "B"))
    assert start == pytest.approx(clearance)
    assert clearance == pytest.approx(crossing_duration * 0.5245098039)
    assert profile.trace[-1][0] == pytest.approx(crossing_duration + 3)
