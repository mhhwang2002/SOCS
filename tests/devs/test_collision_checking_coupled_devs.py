from math import inf

import pytest

from socs.devs import CollisionCheckingCoupledDEVS, CoupledDEVS, DEVSph
from socs.devs.TESBase import PortValue
from socs.devs.TESEngin import ExecutionResult, TESEnginBase


class Probe(DEVSph):
    def __init__(self, name):
        super().__init__(name)
        self.add_input_ports("?move", "?collided")

    def set_initial_state(self):
        self.set_state(("Idle", {"position": -1, "contact": None}))

    def tau(self):
        return 1 if self.phase == "Contact" else inf

    def delta_x(self, event):
        if event.port == "?move":
            self._variable.position = event.value
            return False
        self._variable.contact = self.tNow, event.value
        self.phase = "Contact"
        return True


class CollisionModel(CollisionCheckingCoupledDEVS):
    def collision_pairs(self, t):
        if self.first._variable.position == 0:
            yield self.first, self.second


class StoppingProbe(Probe):
    def set_initial_state(self):
        self.set_state(("Moving", {"position": -1, "contact": None}))

    def tau(self):
        return 10 if self.phase == "Moving" else inf

    def delta_x(self, event):
        if event.port == "?move":
            return super().delta_x(event)
        assert event.port == "?collided"
        self._variable.contact = self.tNow, event
        self.phase = "Collided"
        return True


def test_collision_passivates_both_models_and_ends_engine():
    model = CollisionModel("root", collision_check=True)
    model.add_input_ports("?move")
    group = CoupledDEVS("group")
    group.add_input_ports("?move")
    model.first = StoppingProbe("robot")
    model.second = StoppingProbe("other")
    group.add_components(model.first)
    model.add_components(group, model.second)
    model.add_couple((model, "?move"), (group, "?move"))
    group.add_couple((group, "?move"), (model.first, "?move"))
    engine = TESEnginBase(model)
    assert model.tNext == group.tNext == 10

    assert model.Delta_x(PortValue("?move", 0), 2)

    for robot, partner in ((model.first, "other"), (model.second, "group.robot")):
        timestamp, event = robot._variable.contact
        assert timestamp == 2
        assert event.port == "?collided"
        assert event.value == (partner,)
        assert robot.phase == "Collided"
        assert robot.tNext == inf
    assert model.collision_history == [(2, ("group.robot", "other"))]
    assert model.tNext == group.tNext == inf
    assert engine.execute_one_step() is ExecutionResult.TimeBoundReached


@pytest.mark.parametrize("enabled", [True, False])
def test_checks_after_routing_input_and_notifies_nested_model(enabled):
    model = CollisionModel("root", collision_check=enabled)
    model.add_input_ports("?move")
    group = CoupledDEVS("group")
    group.add_input_ports("?move")
    model.first = Probe("robot")
    model.second = Probe("other")
    group.add_components(model.first)
    model.add_components(group, model.second)
    model.add_couple((model, "?move"), (group, "?move"))
    group.add_couple((group, "?move"), (model.first, "?move"))
    model.set_init_total_state(0)

    model.Delta_x(PortValue("?move", 0), 2)

    assert model.first._variable.position == 0
    if enabled:
        assert model.first._variable.contact == (2, ("other",))
        assert model.second._variable.contact == (2, ("group.robot",))
        assert model.collision_history == [(2, ("group.robot", "other"))]
        assert model.tNext == group.tNext == 3
    else:
        assert model.first._variable.contact is None
        assert model.second._variable.contact is None
        assert model.collision_history == []
        assert model.tNext == inf
