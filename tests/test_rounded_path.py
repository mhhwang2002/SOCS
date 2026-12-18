from math import dist, sqrt

import pytest

from socs.devs.TESBase import PortValue
from socs.robots.serial_arm import JointRobot


PATH = [(0, (0, 0)), (1, (1, 0)), (2, (1, 1)), (3, (2, 1))]


def start(radii, path=PATH):
    robot = JointRobot("arm", path[0][1], (1, 1), report_waypoints=True)
    robot.set_init_total_state(0)
    robot.Delta_x(PortValue("?path", ("job", path, radii)), 0)
    return robot


def test_arc_stop_and_done():
    robot = start([.2, 0])
    t = robot._variable.times[1]
    q, v = robot.joint_state(t)
    assert q == pytest.approx((.8 + .2 / sqrt(2), .2 - .2 / sqrt(2)))
    assert v[0] == pytest.approx(v[1])
    assert v[0] > 0
    while robot.tNext < t:
        robot.Delta_y(robot.tNext)
    assert robot.Delta_y(t).value == ("job", 1, q)
    assert robot.joint_state(t)[1] == pytest.approx(v)
    assert robot.joint_state(2*t) == ((1, 1), (0, 0))
    while robot.phase == "Moving":
        output = robot.Delta_y(robot.tNext)
    assert output.value == ("job", (2, 1))


def test_radius_and_limits():
    robot = start(.6, PATH[:3])
    dt = robot._variable.times[-1] / 1000
    prev = (0, 0)
    for k in range(1001):
        while robot.tNext <= k * dt:
            robot.Delta_y(robot.tNext)
        q, v = robot.joint_state(k * dt)
        if q[0] > .4 and q[1] < .6:
            assert dist(q, (.4, .6)) == pytest.approx(.6)
        for speed, old in zip(v, prev):
            assert abs(speed) <= 1.000001
            assert abs(speed - old) <= 4.000001 * dt
        prev = v


def test_stop_during_arc():
    robot = start(.4)
    t = robot._variable.times[1] * .99
    while robot.tNext < t:
        robot.Delta_y(robot.tNext)
    q, v = robot.joint_state(t)
    robot.Delta_x(PortValue("?stop"), t)
    assert robot.joint_state(t) == (q, v)
    while robot.phase == "Braking":
        output = robot.Delta_y(robot.tNext)
    assert output.port == "!stopped"


@pytest.mark.parametrize("radii", [-1, float("nan"), [.1], [.6, .5]])
def test_invalid_radii(radii):
    with pytest.raises(ValueError):
        start(radii)


def test_six_axis_oblique_turn():
    a = (0,) * 6
    b = (1, 1, 0, 0, 0, 0)
    c = (1, 2, 1, 1, 1, 1)
    robot = JointRobot("arm", a, (1,) * 6)
    robot.set_init_total_state(0)
    robot.Delta_x(PortValue("?path", ("job", [(0, a), (1, b), (3, c)], .3)), 0)
    t = robot._variable.times[1]
    q, v = robot.joint_state(t)
    assert dist(q, b) == pytest.approx(.3 * (sqrt(2 / (1 + 1 / sqrt(10))) - 1))
    assert all(speed > 0 for speed in v)
    while robot.tNext <= t:
        robot.Delta_y(robot.tNext)
    assert robot.joint_state(t)[1] == pytest.approx(v)


def test_straight_and_reversal():
    path = [(0, (0, 0)), (1, (1, 0)), (2, (2, 0))]
    robot = start(.2, path)
    assert robot.joint_state(robot._variable.times[1])[1][0] > 0
    with pytest.raises(ValueError, match="reverses"):
        start(.2, path[:2] + [(2, (0, 0))])


def test_preplanned_playback(monkeypatch):
    from socs.robots.serial_arm import MotionPlanner

    motion = MotionPlanner((1, 1)).path(PATH, [.2, 0])
    robot = JointRobot("arm", PATH[0][1], (1, 1))
    robot.set_init_total_state(0)
    monkeypatch.setattr(MotionPlanner, "path", lambda *args: pytest.fail("replanned"))
    robot.Delta_x(PortValue("?trajectory", ("job", motion)), 0)
    for i in range(61):
        t = motion.duration * i / 60
        while robot.tNext <= t:
            robot.Delta_y(robot.tNext)
        q, v = robot.joint_state(t)
        assert q == pytest.approx(motion.position(t))
        assert v == pytest.approx(motion.velocity(t))


def test_incompatible_plan():
    from socs.robots.serial_arm import MotionPlanner

    robot = JointRobot("arm", (0,), (1,))
    robot.set_init_total_state(0)
    motion = MotionPlanner((2,)).move((0,), (1,))
    with pytest.raises(ValueError, match="limits"):
        robot.Delta_x(PortValue("?trajectory", ("job", motion)), 0)


def test_frame_queries_preserve_devs_event_times():
    from socs.robots.serial_arm import MotionPlanner

    motion = MotionPlanner((1, 1)).path(PATH, [.2, 0])

    def run(fps):
        robot = JointRobot("arm", PATH[0][1], (1, 1), report_waypoints=True)
        robot.set_init_total_state(0)
        robot.Delta_x(PortValue("?trajectory", ("job", motion)), 0)
        events = []
        frame = 0
        while robot.phase == "Moving":
            end = robot.tNext
            while fps and frame / fps < end:
                t = frame / fps
                robot.joint_angles(t)
                motion.acceleration(t)
                motion.joint_phases(t)
                frame += 1
            output = robot.Delta_y(robot.tNext)
            events.append((robot.tNow, robot.phase, output.port if output else None))
        return events

    baseline = run(None)
    assert baseline[-1] == (motion.duration, "Idle", "!done")
    for fps in (30, 60, 144):
        assert run(fps) == baseline
