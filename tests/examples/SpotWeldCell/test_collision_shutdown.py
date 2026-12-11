from math import inf
from types import SimpleNamespace

from socs.devs.TESEngin import ExecutionResult, TESEnginBase
from socs.spatial import OBB, Sweep

from examples.SpotWeldCell import WeldTraffic


def test_weld_cell_stops_both_robots_on_between_tick_collision(monkeypatch):
    axes = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))

    def occupancy(_arm, joints, _closure):
        return Sweep(3, (OBB((*joints[:2], 0.), axes, (.1, .1, .1)),))

    def command(name, start, end):
        targets = tuple(((*point, 0., 0., 0., 0.), 0.) for point in (start, end))
        frames = tuple(occupancy(None, *target) for target in targets)
        return (WeldTraffic.Command(name, 0, "transfer", frames, targets),)

    # Endpoints are disjoint at both command ticks; the paths meet halfway.
    paths = {"A": command("A", (-1., 0.), (1., 0.)),
             "D": command("D", (0., -1.), (0., 1.))}
    arms = [SimpleNamespace(edge=SimpleNamespace(name=name)) for name in paths]
    monkeypatch.setattr(WeldTraffic, "occupancy", occupancy)
    cell = WeldTraffic.WeldCell(paths, None, None, arms=arms, collision_check=True, stop_on_collision=True)
    engine = TESEnginBase(cell)
    engine.bVerbose = False

    assert engine.execute_one_step() is ExecutionResult.ScheduledEventOccurred
    assert all(robot.phase == "Moving" for robot in cell.robots.values())
    assert cell.tNext == 1
    assert not cell.collision_history

    assert cell.Delta_x(None, .5)

    assert cell.collision_history == [(.5, ("A", "D"))]
    for name, partner in (("A", "D"), ("D", "A")):
        robot = cell.robots[name]
        assert robot._variable.last_collision == (.5, (partner,))
        assert robot.phase == "Collided"
        assert robot.pose_at(.75) == ((0.,) * 6, 0.)
        assert robot.tNext == inf
    assert not cell.controller.traffic.completed
    assert cell.tNext == inf
    assert engine.execute_one_step() is ExecutionResult.TimeBoundReached
