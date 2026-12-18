from graphlib import CycleError
from math import isfinite

import pytest

from socs.devs import CoupledDEVS
from socs.devs.TESBase import PortValue
from socs.planning import MotionCompleted, UntimedWaypoint as Point
from socs.robots.serial_arm import JointRobot
from socs.robots.serial_arm.traffic_controller import MultiRobotDEVSController


def cell_for(routes, zones=None):
    cell = CoupledDEVS("cell")
    controller = MultiRobotDEVSController(routes, "run", zones=zones)
    robots = [JointRobot(str(i), route[0].pose, (1.,), controller_index=i)
              for i, route in enumerate(routes)]
    cell.add_components(controller, *robots)
    controller.connect(cell, robots)
    cell.set_init_total_state(0.)
    return cell, controller, robots


def drain(cell):
    while isfinite(cell.tNext):
        cell.Delta_y(cell.tNext)


def test_three_robots_serialize_shared_zone_and_run_disjoint_blocks():
    routes = [(Point((0.,)), Point((1.,)), Point((2.,)))]*3
    cell, control, arms = cell_for(routes, {(i, 0): {"cell"} for i in range(3)})
    drain(cell)
    board = control.roadmap
    assert board.finished == {0, 1, 2}
    assert not board.pending and not board.active
    jobs = sorted((board.job_state["run", i, 0] for i in range(3)), key=lambda j:j["start_s"])
    assert jobs[0]["start_s"] == 0
    for first, second in zip(jobs, jobs[1:]):
        assert first["release_s"] == second["start_s"]
        assert board.job_state["run", first["robot"], 1]["start_s"] == second["start_s"]
    assert all(arm.phase == "Idle" for arm in arms)


def test_signal_dependency_and_via_without_stop():
    release = MotionCompleted(0, 1)
    routes = [(Point((0.,)), Point((.5,), rounding=5, emit=release), Point((1.,))),
              (Point((0.,), wait_for=release), Point((1.,)))]
    cell, control, _ = cell_for(routes)
    drain(cell)
    board = control.roadmap
    assert ("run", 0, 1) not in board.job_state
    assert 0 < board.job_state["run", 1, 0]["start_s"] < board.job_state["run", 0, 0]["done_s"]


def test_deadlock_and_missing_signal_are_rejected():
    with pytest.raises(CycleError):
        cell_for([(Point((0.,), wait_for=MotionCompleted(1-i, 1)), Point((1.,))) for i in range(2)])
    with pytest.raises(ValueError, match="Missing"):
        cell_for([(Point((0.,), wait_for=MotionCompleted(2, 1)), Point((1.,)))])


def test_halt_does_not_release_unfinished_block():
    cell, control, arms = cell_for([(Point((0.,)), Point((1.,)))])
    while cell.tNext == 0:
        cell.Delta_y(0.)
    control.Delta_x(PortValue("?stop"), .1)
    cell.update_tn()
    drain(cell)
    assert control.phase == "Halted" and arms[0].phase == "Stopped"
    assert not control.roadmap.job_state["run", 0, 0]["released"]
