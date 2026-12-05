from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree

import pytest

from examples.SingleArmCell.motion import PICK, PLACE, TOOL_OFFSET, forward_kinematics
from examples.SingleArmCell.moveit_bridge import (
    JOINT_NAMES, TRANSFER_HEIGHT, planning_cell, trajectory_document, transfer_endpoints,
)
from examples.SingleArmCell.trajectory import parse_trajectory


def test_planning_robot_and_export_use_the_socs_joint_names():
    model = Path(__file__).resolve().parents[2] / "examples/SingleArmCell/moveit/socs_arm.urdf"
    robot = ElementTree.parse(model)
    active = [joint.attrib["name"] for joint in robot.findall("joint") if joint.find("mimic") is None]
    assert active == list(JOINT_NAMES)
    for target, joints in zip((PICK, PLACE), transfer_endpoints()):
        _, _, (x, y, z) = forward_kinematics(*joints)
        assert (x, y, z - TOOL_OFFSET) == pytest.approx((*target[:2], TRANSFER_HEIGHT))


def test_export_round_trips_time_and_joint_order_through_the_viewer_loader():
    start, end = transfer_endpoints()
    fixture = SimpleNamespace(
        joint_names=list(reversed(JOINT_NAMES)),
        points=[
            SimpleNamespace(positions=tuple(reversed(values)), velocities=(0.0, 0.0, 0.0),
                            time_from_start=SimpleNamespace(sec=0, nanosec=nanosec))
            for values, nanosec in ((start, 0), (end, 750_000_000))
        ],
    )
    result = parse_trajectory(trajectory_document(fixture))
    assert result.duration == 0.75
    assert result.at(0.0) == start
    assert result.at(0.75) == end


def test_both_planners_get_the_same_obstacles_in_their_local_frames():
    namespace_a, obstacles_a = planning_cell("A")
    namespace_b, obstacles_b = planning_cell("B")
    assert namespace_a != namespace_b
    assert [name for name, _, _ in obstacles_a] == ["fixture-a", "fixture-b", "worktable"]
    assert obstacles_a[0][1] == pytest.approx(obstacles_b[1][1])
    for (name_a, center_a, size_a), (name_b, center_b, size_b) in zip(obstacles_a, obstacles_b, strict=True):
        assert (name_a, size_a) == (name_b, size_b)
        assert center_a == pytest.approx((center_b[0] - 1.30, *center_b[1:]))
