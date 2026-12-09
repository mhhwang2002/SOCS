from itertools import combinations
from json import loads

import pytest

from examples.SingleArmCell.abb_irb120_demo import SIM_ACCELERATION_LIMITS
from examples.SingleArmCell.abb_inspection import inspection_path, tray_center
from examples.SingleArmCell.abb_stacking import stack_height, stack_jobs
from examples.SingleArmCell.abb_triangle import (
    ASSET, SPEED_LIMITS, arm_path, bases, local_link_boxes, motion_sweeps, replay, robot_boxes,
)
from examples.SingleArmCell.joint_profile import brake_axis, plan_profiles


def test_braking_boxes_stay_inside_the_preapproved_abb_sweep():
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    joints = geometry["joints"]
    parts = local_link_boxes(geometry)
    base = bases(1.30)[0]
    path = arm_path(0)
    _, profiles = plan_profiles(path, SPEED_LIMITS, SIM_ACCELERATION_LIMITS)
    envelopes = motion_sweeps(base, path, joints, parts)
    for sweep, segment in zip(envelopes, profiles, strict=True):
        for step in range(13):
            t = step * segment[0].duration / 12
            positions, velocities = zip(*(axis.at(t) for axis in segment))
            braking = tuple(zip(positions, velocities, SIM_ACCELERATION_LIMITS))
            stop_duration = max(abs(v) / a for _, v, a in braking)
            for elapsed in (0, stop_duration / 2, stop_duration):
                pose = tuple(brake_axis(q, v, a, elapsed)[0] for q, v, a in braking)
                boxes = robot_boxes(base, pose, joints, parts)
                for bounds, (_, box) in zip(sweep.regions, boxes, strict=True):
                    for i, (lower, upper) in enumerate(zip(bounds.lower, bounds.upper)):
                        extent = sum(abs(axis[i]) * half for axis, half in zip(box.axes, box.half_sizes))
                        assert lower <= box.center[i] - extent
                        assert upper >= box.center[i] + extent


def test_coupled_controller_dispatches_after_waypoint_release_and_halts_on_stop():
    frames, outputs, _ = replay(1.30, reserved=True)
    assert [(t, port) for t, port in outputs if port.endswith("_admitted")] == [
        (0, "!A_admitted"), (3, "!B_admitted"), (6, "!C_admitted"),
    ]
    assert frames[-1][0] == 10
    assert all(not frame[3] for frame in frames)

    frames, outputs, _ = replay(1.30, stop_at=3.5, reserved=True)
    assert "!C_admitted" not in [port for _, port in outputs]
    assert frames[-1][2] == ("Stopped",) * 3
    assert frames[-1][0] > 3.5
    assert all(not frame[3] for frame in frames)


def test_close_inspection_cell_resolves_conflicting_scans_and_returns_all_parts():
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    joints = geometry["joints"]
    parts = local_link_boxes(geometry)
    scan_boxes = []
    for base in bases(.78):
        path = inspection_path(base)
        pick_boxes = robot_boxes(base, path[1][1], joints, parts, payload=True)
        assert pick_boxes[-1][1].center[:2] == pytest.approx(tray_center(base))
        scan_boxes.append(robot_boxes(base, path[5][1], joints, parts, payload=True))
    assert all(any(a.intersects(b) for _, a in left for _, b in right)
               for left, right in combinations(scan_boxes, 2))

    frames, outputs, _ = replay(.78, sample_rate=20, inspection=True)
    for name in "ABC":
        assert [port.split("_")[1] for _, port in outputs if port.startswith(f"!{name}_")] == [
            "admitted", "pick", "inspected", "place", "done",
        ]
    assert frames[-1][0] == pytest.approx(32.0)
    assert not any(frame[3] for frame in frames)


def test_stack_controller_allows_parallel_pickup_and_assigns_top_cube_to_a():
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    joints = geometry["joints"]
    parts = local_link_boxes(geometry)
    for level, base in enumerate(bases(.78)):
        jobs = stack_jobs(base, level)
        for stage, expected_level in (("stack", level), ("retrieve", 2 - level)):
            job = jobs[stage]
            pose = job.path[job.marker[0]][1]
            cube = robot_boxes(base, pose, joints, parts, payload=True)[-1][1]
            assert cube.center == pytest.approx((0, 0, stack_height(expected_level)))

    frames, outputs, _ = replay(.78, sample_rate=5, stacking=True)
    assert {(round(t, 2), port) for t, port in outputs if port.endswith("_pick")} == {
        (.65, f"!{name}_pick") for name in "ABC"
    }
    central = [port for _, port in outputs if port.endswith(("_stacked", "_retrieved"))]
    assert central == ([f"!{name}_stacked" for name in "ABC"]
                       + [f"!{name}_retrieved" for name in "ABC"])
    assert [port for _, port in outputs if port.endswith("_place")] == [f"!{name}_place" for name in "ABC"]
    assert frames[-1][2] == ("Idle",) * 3
    assert not any(frame[3] for frame in frames)
