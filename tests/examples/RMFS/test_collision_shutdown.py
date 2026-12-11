from math import inf

from socs.devs.TESBase import PortValue
from socs.devs.TESEngin import ExecutionResult, TESEnginBase

from examples.RMFS.MRobot import MRobot
from examples.RMFS.model import RMFS


def test_rmfs_robots_stop_when_routes_collide():
    model = RMFS(collision_check=True)
    points = {0: (0., 0.), 1: (4., 0.)}
    left = MRobot("left", 0, lift_up=False, control_points=points, stop_on_collision=True)
    right = MRobot("right", 1, lift_up=False, control_points=points, stop_on_collision=True)
    model.add_input_ports("?left", "?right")
    model.add_components(left, right)
    model.add_couple((model, "?left"), (left, "?command"))
    model.add_couple((model, "?right"), (right, "?command"))
    engine = TESEnginBase(model)
    engine.bVerbose = False
    model.Delta_x(PortValue("?left", (0, 1)), 0.)
    model.Delta_x(PortValue("?right", (1, 0)), 0.)
    assert engine.execute_one_step() is ExecutionResult.ScheduledEventOccurred
    assert engine.execute_one_step() is ExecutionResult.ScheduledEventOccurred
    assert left.phase == right.phase == "MoveTo"
    assert 3.0 < model.tNext < inf
    assert model.collision_history == []

    assert model.Delta_x(None, 3.0)

    assert model.collision_history == [(3.0, ("left", "right"))]
    assert left.phase == right.phase == "Collided"
    assert left._variable.collision_partners == ("right",)
    assert right._variable.collision_partners == ("left",)
    assert left._variable.velocity == right._variable.velocity == 0.
    assert left.tNext == right.tNext == model.tNext == inf
    assert engine.execute_one_step() is ExecutionResult.TimeBoundReached
