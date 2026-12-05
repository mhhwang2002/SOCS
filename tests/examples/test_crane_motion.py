"""Regression checks for incremental crane motion and independent axis clocks."""

from copy import deepcopy
from math import inf

import pytest

from examples.ASRS.asrs_devs import Crane, motion_position
from examples.ASRS_2ForkCrane.asrs_devs import TwoForkCrane


@pytest.mark.parametrize("model_type,targets", [
    (Crane, {"X": 15.0, "Y": 0.5, "Z": 2.5, "fork_lift": 0.12}),
    (TwoForkCrane, {"X": 15.0, "Z": 2.5, "Fork1Reach": 1.05,
                    "Fork2Reach": 0.3, "Fork1Lift": 0.12}),
])
@pytest.mark.parametrize("interval", [inf, 0.07])
def test_crane_incremental_motion_matches_analytical_profile(model_type, targets, interval):
    model = model_type()
    model.set_init_total_state(0)
    model.phase = "moving"
    model._move_start_time = 0
    model._profiles = {axis: model._make_profile(axis, target)
                       for axis, target in targets.items()}
    originals = deepcopy(model._profiles)
    model.tNext = model.ta()
    restored = False
    while model._profiles:
        time = min(model.tNext, model.tNow + interval)
        model.Delta_x(None, time)
        for axis in model._profiles:
            profile = dict(originals[axis])
            for source, destination in (
                ("acceleration_time", "accel_time"),
                ("deceleration_time", "decel_time"),
                ("acceleration_distance", "accel_distance"),
            ):
                if source in profile:
                    profile[destination] = profile[source]
            assert model._get_axis(axis) == pytest.approx(
                motion_position(profile, time), abs=1e-9,
            )
        if not restored:
            snapshot = deepcopy(model.get_snapshot())
            clock = model.tLast, model.tNow, model.tNext
            model.Delta_x(None, min(time + 0.01, model.tNext))
            model.set_snapshot(snapshot)
            model.tLast, model.tNow, model.tNext = clock
            restored = True
        if time == model.tNext:
            model.Delta_y(time)
    for axis, target in targets.items():
        assert model._get_axis(axis) == target
