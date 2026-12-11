from types import SimpleNamespace

import pytest

from socs.spatial import OBB, Sweep
from socs.spatial.polyhedral_sweep import SweptPart, box_intervals, enclose_endpoints

from examples.SpotWeldCell.MultiRobotPathPlanner import CoupledSweepingRRT, CoupledTimedRRT, split
from examples.SpotWeldCell.ClearWeldPlan import opening_pair
from examples.SpotWeldCell.WeldPointPlanner import sweeps_intersect
from examples.SpotWeldCell.WeldSweptGeometry import WeldPolyhedralSweeper
from examples.SpotWeldCell import WeldBrowserReplay, WeldTraffic


AXES = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))


def joints(x, y):
    return (x, y, 0., 0., 0., 0.)


@pytest.mark.parametrize("check", [True, False])
def test_weld_collision_diagnostics_do_not_gate_playback(monkeypatch, check):
    option = "--collision-check" if check else "--no-collision-check"
    monkeypatch.setattr("sys.argv", ["WeldTraffic", "--animate", option])
    traffic = SimpleNamespace(log=[], completed={"A": 12, "D": 12}, wait={"A": 0, "D": 0},
                              executed=[], recovery_seconds=0., collision_samples=[])
    arms = [SimpleNamespace(edge=SimpleNamespace(name="A"))]
    planner = SimpleNamespace(single=object(), paired=object())
    monkeypatch.setattr(WeldTraffic, "build_experiment", lambda *_: (arms, {"A": (), "D": ()}, planner))

    def run(_paths, single, paired, *, arms, collision_check):
        assert (single, paired) == (planner.single, planner.paired)
        if collision_check:
            traffic.collision_samples.append(2.25)
        return traffic

    monkeypatch.setattr(WeldTraffic, "run", run)
    monkeypatch.setattr(WeldTraffic, "replay_commands", lambda *_: {})
    highlighted = []
    monkeypatch.setattr(WeldTraffic, "find_spec", lambda _: None)
    monkeypatch.setattr(WeldBrowserReplay, "animate_browser", lambda *_, highlights: highlighted.append(highlights))
    assert WeldTraffic.main() == int(check)
    assert traffic.collision_samples == ([2.25] if check else [])
    assert highlighted == [frozenset(range(2, 12)) if check else frozenset()]


def test_weld_cell_notifies_both_robots_of_contact(monkeypatch):
    pose = joints(0, 0), 0.
    occupied = clear_pose(0, pose[0])[1]
    monkeypatch.setattr(WeldTraffic, "occupancy", lambda *_: occupied)
    arms = tuple(SimpleNamespace(edge=SimpleNamespace(name=name)) for name in ("A", "D"))
    paths = {name: (WeldTraffic.Command(name, 0, "transfer", (occupied, occupied), (pose, pose)),)
             for name in ("A", "D")}
    model = WeldTraffic.WeldCell(paths, None, None, arms=arms, collision_check=True)
    model.set_init_total_state(0)
    model.Delta_x(None, 0)
    assert model.collision_history == [(0, ("A", "D"))]
    assert model.robots["A"]._variable.last_collision == (0, ("D",))
    assert model.robots["D"]._variable.last_collision == (0, ("A",))


def test_weld_collision_sampling_preserves_integer_dispatch_ticks(monkeypatch):
    arms = tuple(SimpleNamespace(edge=SimpleNamespace(name=name)) for name in ("A", "D"))
    paths = {}
    for name, x in (("A", 0), ("D", 2)):
        pose = joints(x, 0), 0.
        occupied = clear_pose(0, pose[0])[1]
        paths[name] = tuple(WeldTraffic.Command(name, i, "transfer", (occupied, occupied), (pose, pose))
                            for i in range(2))
    monkeypatch.setattr(WeldTraffic, "occupancy", lambda _arm, pose, _closure: clear_pose(0, pose)[1])
    traffic = WeldTraffic.run(paths, arms=arms, collision_check=True)
    assert traffic.completed == {"A": 2, "D": 2}
    assert traffic.collision_samples == []


def clear_pose(_robot, pose):
    return True, Sweep(3, (OBB((*pose[:2], 0.), AXES, (.05, .05, .05)),))


def clear_pair(pose):
    a, d = split(pose)
    return not sweeps_intersect(clear_pose(0, a)[1], clear_pose(1, d)[1])


def translating_sweep(robot, start, end):
    a, b = (clear_pose(robot, q)[1].regions[0] for q in (start, end))
    return (SweptPart(enclose_endpoints(box_intervals(a), box_intervals(b), 0.), a, b, 0.),)


def test_polyhedral_enclosure_contains_rotating_links_and_moving_jaw():
    arm = opening_pair(.01)[0]
    planner = WeldPolyhedralSweeper(arm)
    start = arm.homes[0].joints
    end = tuple(q + delta for q, delta in zip(start, (.4, -.2, .3, .1, -.3, .2), strict=True))
    swept = planner.segment(start, end, 0., 1.)
    for i in range(1, 20):
        u = i / 20
        posture = tuple(a + u * (b - a) for a, b in zip(start, end))
        for motion, instant in zip(swept, planner.intervals(posture, u), strict=True):
            bounds = motion.intervals
            assert all(bounds[k] <= instant[k] <= instant[k + 1] <= bounds[k + 1]
                       for k in range(0, len(bounds), 2))


def test_fixture_check_rejects_collision_between_clear_endpoints():
    arm = opening_pair(.01)[0]
    middle = arm.homes[0].joints
    start = (middle[0] - .5, *middle[1:])
    end = (middle[0] + .5, *middle[1:])
    tip = WeldPolyhedralSweeper(arm).boxes(middle, 0.)[-1]
    arm.obstacles = (("fixture", OBB(tip.center, AXES, (.001, .001, .001))),)
    planner = WeldPolyhedralSweeper(arm)
    assert planner.fixture_clear(start, start)
    assert planner.fixture_clear(end, end)
    assert not planner.fixture_clear(start, end)


def test_sweeping_splits_edge_with_overlapping_untimed_sweeps():
    start = joints(0, 0) + joints(1, 0)
    end = joints(2, 0) + joints(3, 0)
    planner = CoupledSweepingRRT(clear_pose, translating_sweep)
    assert not planner.edge_free(start, end)
    path = planner.plan((start, end))
    assert path is not None and path.barriers
    ticks = (0, *path.barriers, len(path.poses) - 1)
    assert all(planner.edge_free(path.poses[a], path.poses[b]) for a, b in zip(ticks, ticks[1:]))


def test_timed_edge_can_move_robots_at_different_rates():
    start = joints(0, 0) + joints(1, -2)
    end = joints(2, 0) + joints(1, 2)
    midpoint = tuple((a + b) / 2 for a, b in zip(start, end))
    assert not clear_pair(midpoint)
    assert not CoupledSweepingRRT(clear_pose, translating_sweep).can_extend(start, end)

    path = CoupledTimedRRT(clear_pair).plan((start, end))
    assert path is not None and not path.barriers
    assert path.poses[0] == start and path.poses[-1] == end
    assert all(map(clear_pair, path.poses))
    a, d = split(path.poses[len(path.poses) // 2])
    assert a == split(end)[0] and d != split(end)[1]
