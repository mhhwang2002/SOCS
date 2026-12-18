from math import pi, sqrt

import pytest

from socs.robots.serial_arm import MotionPlanner


def test_negative_direction_and_switches():
    planner = MotionPlanner((2, 2))
    motion = planner.move((1, 0), (0, 0))
    dt = motion.duration
    assert motion.acceleration(0)[0] < 0
    assert motion.joint_phases(0) == ("Accelerating", "Holding")
    assert motion.joint_phases(dt / 4) == ("Cruising", "Holding")
    assert motion.acceleration(dt / 4) == (0, 0)
    assert motion.joint_phases(.75 * dt) == ("Decelerating", "Holding")
    assert motion.acceleration(.75 * dt)[0] > 0
    for t in (-1, dt, dt + 1):
        assert motion.acceleration(t) == (0, 0)
        assert motion.joint_phases(t) == ("Holding", "Holding")
    assert planner.move((0, 0), (0, 0)).joint_phases(0) == ("Holding", "Holding")


def test_constant_path_speed_still_accelerates_on_arc():
    radius = .4
    half_arc = radius * pi / 4
    # Match distance and requested duration so both interior legs cruise.
    times = (0, 1 - radius + half_arc, 2 - 3*radius + 3*half_arc,
             3 - 5*radius + 5*half_arc, 4 - 6*radius + 6*half_arc)
    points = [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2)]
    motion = MotionPlanner((2, 2), (10, 10)).path(zip(times, points), radius)
    t = motion.times[2]
    expected = 1 / (radius * sqrt(2))
    assert motion.acceleration(t) == pytest.approx((expected, -expected))
    assert motion.joint_phases(t) == ("Accelerating", "Decelerating")
    assert motion.joint_phases(t - half_arc - .1) == ("Holding", "Cruising")
    assert motion.joint_phases(t + half_arc + .1) == ("Cruising", "Holding")


def test_arc_acceleration_matches_velocity_derivative():
    motion = MotionPlanner((1,) * 6, (2,) * 6).path([
        (0, (0,) * 6), (1, (1, -1, 0, 0, 0, 0)), (3, (1, -2, 1, 1, -1, 0)),
    ], .6)
    h = 1e-5
    for fraction in (.1, .5, .95, .99, 1.01, 1.05, 1.49, 1.51, 2.8):
        t = fraction * motion.times[1]
        a = motion.acceleration(t)
        numerical = tuple((b - c) / (2*h) for b, c in zip(
            motion.velocity(t+h), motion.velocity(t-h)))
        assert a == pytest.approx(numerical, abs=1e-8)
        assert max(map(abs, a)) <= 2
        assert motion.joint_phases(t)[-1] == "Holding"


def test_reverse_and_dwell():
    motion = MotionPlanner((1,)).path([(0, (0,)), (1, (1,)), (2, (1,)), (3, (0,))], 0)
    assert motion.joint_phases(motion.times[1]) == ("Holding",)
    assert motion.joint_phases(motion.times[2]) == ("Accelerating",)
    with pytest.raises(ValueError):
        motion.acceleration(float("nan"))


def test_percent_uses_shorter_joint_distance_and_turn_angle():
    planner = MotionPlanner((2, 2))
    # Lengths 2 and 1, turn 60 degrees. 20% trims 0.1 rad on each edge.
    points = [(0, (0, 0)), (1, (2, 0)), (2, (2.5, sqrt(3)/2))]
    relative = planner.path(points, rounding=20)
    absolute = planner.path(points, radii=.1 * sqrt(3))
    assert relative.times == pytest.approx(absolute.times)
    for i in range(21):
        t = relative.duration * i / 20
        assert relative.position(t) == pytest.approx(absolute.position(t))
        assert relative.velocity(t) == pytest.approx(absolute.velocity(t))


def test_adjacent_full_rounding_and_stop():
    planner = MotionPlanner((1, 1))
    points = list(enumerate([(0, 0), (1, 0), (1, 1), (2, 1), (2, 2)]))
    motion = planner.path(points, rounding=[100, 100, 0])
    assert motion == planner.path(points, radii=[.5, .5, 0])
    assert motion.velocity(motion.times[3]) == (0, 0)


@pytest.mark.parametrize("value", [-1, 101, float("nan"), [20, 30]])
def test_percent_validation(value):
    planner = MotionPlanner((1, 1))
    points = list(enumerate([(0, 0), (1, 0), (1, 1)]))
    with pytest.raises(ValueError):
        planner.path(points, rounding=value)
    with pytest.raises(ValueError):
        planner.path(points, radii=.1, rounding=20)
