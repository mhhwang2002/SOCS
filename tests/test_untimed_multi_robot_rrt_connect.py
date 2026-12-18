import pytest

from socs.planning import UntimedMultiRobotPlanner, UntimedMultiRobotRRTConnect
from socs.planning.rrt_connect import _Tree


class ClearProbe:
    def check_joint_batch(self, poses):
        return [[] for _ in poses]


class StubSweeper:
    bounds = "26-dop"

    def compute(self, path):
        return tuple(zip(path, path[1:]))


class SingleMoveSVH:
    def build(self, bounds):
        return bounds[0][0], bounds[-1][1]

    def query(self, first, second):
        class Result:
            intersects = first[0] != first[1] and second[0] != second[1]
        return Result()


def test_untimed_extend_and_connect_try_a_waiting_robot():
    planner = UntimedMultiRobotRRTConnect(
        ClearProbe(), limits=((0., 1.), (0., 1.)), robot_coordinates=((0,), (1,)),
        sweepers=(StubSweeper(), StubSweeper()), svh=SingleMoveSVH(),
        step=2., batch_size=1, connect_steps=2,
    )
    first = _Tree((0., 0.))
    second = _Tree((1., 1.))
    nodes = planner._extend_batch(first, ((1., 1.),), planner.edges_free)
    assert first.nodes[nodes[0]] == (1., 0.)
    assert planner._connect_batch(first, second, nodes, planner.edges_free) == (nodes[0], 1)
    path = planner.solve((0., 0.), (1., 1.), iterations=100)
    assert path[0] == (0., 0.) and path[-1] == (1., 1.) and len(path) >= 3
    assert all(planner.edges_free(zip(path, path[1:])))
    biased = planner.solve((0., 0.), (1., 1.), iterations=100, pattern_bias=True)
    assert biased[0] == (0., 0.) and biased[-1] == (1., 1.)
    assert all(planner.edges_free(zip(biased, biased[1:])))

    alternatives = UntimedMultiRobotPlanner(planner).plan((0., 0.), (1., 1.))
    assert alternatives.endpoint_bits == (0, 0, 0, 0)
    assert [(c.strategy, c.first_robot) for c in alternatives.candidates] == [
        ("start_wait", 0), ("start_wait", 1),
    ]


def test_untimed_cuda_scene_checks_moving_and_fixed_link_bounds():
    cp = pytest.importorskip("cupy")
    if not cp.cuda.is_available():
        pytest.skip("CUDA is unavailable")
    from math import pi

    from socs.collision_probe.kinematics import KinematicFrame, KinematicModel

    model = KinematicModel((
        KinematicFrame("a", None, axis=(0, 0, 1)),
        KinematicFrame("b", None, axis=(0, 0, 1)),
    ))
    mesh = ((1., 0., 0.), (1.1, 0., 0.), (1., 0.1, 0.))
    scene = {"robots": [{"links": [{"id": name, "triangle": mesh}]} for name in ("a", "b")],
             "obstacles": []}
    planner = UntimedMultiRobotRRTConnect.from_scene(
        scene, kinematics=model, limits=((-pi, pi), (-pi, pi)),
    )
    start = (0., pi)
    assert planner.edges_free([(start, start), (start, (0.2, pi)), (start, (pi, pi))]) == (True, True, False)
    assert planner.endpoint_pattern(start, (pi, 0.)) == (1, 1, 1, 1)

def test_mutual_goal_collects_distinct_poses_for_both_orders(monkeypatch):
    solver = UntimedMultiRobotRRTConnect(
        ClearProbe(), limits=((-2., 2.),)*2, robot_coordinates=((0,), (1,)),
        sweepers=(StubSweeper(), StubSweeper()), svh=SingleMoveSVH(),
    )
    monkeypatch.setattr(solver, "endpoint_pattern", lambda *args, **kwargs: (0, 1, 0, 1))
    plan = UntimedMultiRobotPlanner(solver).plan((0., 0.), (1., 1.), iterations=2)
    assert len(plan.candidates) == 4
    for first in (0, 1):
        choices = [c for c in plan.candidates if c.first_robot == first]
        assert {c.waiting_pose for c in choices} == {(1.+.55,), (1.-.55,)}
        for c in choices:
            assert c.strategy == "yield_and_resume"
            progress = c.yield_progress
            assert progress.yielding_robot == 1-first
            assert progress.limits == (0,)*100 + (100,)
            assert progress.allowed_pose(99) == (0.,)
            assert progress.allowed_pose(100) == (1.,)
            with pytest.raises(ValueError):
                progress.allowed_pose(-1)
            assert c.path[1][first] == 0. and c.path[2][first] == 1.
            assert c.path[1][1-first] == c.path[2][1-first] == c.waiting_pose[0]


def test_progress_preserves_outbound_corner_without_extra_stops(monkeypatch):
    solver = UntimedMultiRobotRRTConnect(
        ClearProbe(), limits=((-2., 2.),)*2, robot_coordinates=((0,), (1,)),
        sweepers=(StubSweeper(), StubSweeper()), svh=SingleMoveSVH(),
    )
    path = ((0., 0.), (-.5, 0.), (.5, 0.), (.5, 1.), (1., 1.))
    monkeypatch.setattr(solver, "endpoint_pattern", lambda *args, **kwargs: (0, 1, 0, 1))
    def staged(*args, **kwargs):
        if args[5] == (0,):
            yield path, 1
    monkeypatch.setattr(solver, "_parking_paths", staged)
    planner = UntimedMultiRobotPlanner(solver)
    candidate, = planner.plan(path[0], path[-1], progress_segments=2).candidates
    assert candidate.path == path
    assert candidate.yield_progress.outbound == ((0.,), (-.25,), (-.5,), (0.,), (.5,))
    assert candidate.yield_progress.passage == ((0.,), (.5,), (1.,))
    assert candidate.yield_progress.limits == (0, 0, 0, 0, 2)
    with pytest.raises(ValueError):
        planner.plan(path[0], path[-1], progress_segments=0)
