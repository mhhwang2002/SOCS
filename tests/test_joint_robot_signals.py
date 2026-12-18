from math import inf

import pytest

from socs.devs.TESBase import PortValue
from socs.planning import MotionCompleted, UntimedWaypoint as Point
from socs.robots.serial_arm import JointRobot


def launch(route):
    robot = JointRobot("A", route[0].pose, (2.,)*len(route[0].pose))
    robot.set_init_total_state(0)
    robot.Delta_x(PortValue("?route", ("run", route)), 0)
    while robot.phase in ("Arrived", "Dispatch"):
        robot.Delta_y(robot.tNext)
    return robot


def drain(robot):
    events = []
    while robot.tNext < inf:
        event = robot.Delta_y(robot.tNext)
        if event:
            events.append(event)
    return events


def test_early_and_stale_completion_preserve_schedule():
    signal = MotionCompleted(1, 2)
    robot = launch([Point((0.,)), Point((1.,), wait_for=signal), Point((2.,))])
    boundary = robot.tNext
    robot.Delta_x(PortValue("?motion_completed", ("run", signal)), boundary/2)
    assert robot.tNext == boundary
    assert [e.port for e in drain(robot)] == ["!done"]
    assert robot.phase == "Idle"
    robot.Delta_x(PortValue("?route", ("next", [Point((2.,), wait_for=signal), Point((1.,))])), robot.tNow)
    assert not drain(robot)
    assert robot.phase == "WaitSignal" and robot.tNext == inf
    for payload in (("run", signal), ("next", MotionCompleted(1, 1))):
        robot.Delta_x(PortValue("?motion_completed", payload), robot.tNow+1)
        assert robot.tNext == inf
    robot.Delta_x(PortValue("?motion_completed", ("next", signal)), robot.tNow+1)
    assert robot.tNext == robot.tNow
    assert drain(robot)[0].value == ("next", (1.,))


def test_arrival_emits_before_wait_and_retains_future_signal():
    first, later = MotionCompleted(1, 1), MotionCompleted(1, 2)
    own = MotionCompleted(0, 1)
    robot = launch([Point((0.,)), Point((1.,), wait_for=first, emit=own),
                    Point((2.,), wait_for=later), Point((3.,), emit=MotionCompleted(0, 3))])
    assert drain(robot)[0].value == ("run", own)
    assert robot.phase == "WaitSignal"
    robot.Delta_x(PortValue("?motion_completed", ("run", later)), robot.tNow+1)
    assert robot.tNext == inf
    robot.Delta_x(PortValue("?motion_completed", ("run", first)), robot.tNow+1)
    assert [e.port for e in drain(robot)] == ["!motion_completed", "!done"]


def test_arc_signal_at_tangent_not_midpoint():
    signal = MotionCompleted(0, 1)
    robot = launch([Point((0., 0.)), Point((1., 0.), rounding=5, emit=signal), Point((1., 1.))])
    while robot.phase == "Moving":
        event = robot.Delta_y(robot.tNext)
        if event:
            assert event.value == ("run", signal)
            q, velocity = robot.joint_state(robot.tNow)
            assert q == pytest.approx((1., .025))
            assert velocity[1] > 0
            break
    else:
        pytest.fail("Missing arc completion")
    assert drain(robot)[0].port == "!done"


def test_stop_cancels_wait():
    robot = launch([Point((0.,), wait_for=MotionCompleted(1, 1)), Point((1.,))])
    robot.Delta_x(PortValue("?stop"), 1.)
    assert [event.port for event in drain(robot)] == ["!stopped"]
    assert robot.phase == "Stopped"


def test_simultaneous_arrivals_exchange_signals_without_deadlock():
    from examples.SpotWeldCell.abb_signal_devs import simulate

    routes = []
    for arm in range(2):
        routes.append([Point((0.,)*6),
                       Point((.1,)*6, wait_for=MotionCompleted(1-arm, 1),
                             emit=MotionCompleted(arm, 1)),
                       Point((.2,)*6)])
    result = simulate(routes, "simultaneous", controlled=False)
    assert result["wait_s"] == [0., 0.]
    assert result["done_s"][0] == result["done_s"][1]
    assert sum(e["event"] == "completed" for e in result["events"]) == 2
