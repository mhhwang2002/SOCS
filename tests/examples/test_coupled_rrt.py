from collections import defaultdict

import pytest

from examples.MultiArmCell.coupled_rrt import (
    ARM_OFFSETS, FOUR_ARM_OFFSETS, CellCollision, joint_trajectories, plan_facing, replay, rrt_connect,
)
from examples.SingleArmCell.moveit_bridge import transfer_endpoints


@pytest.mark.parametrize("offsets", (ARM_OFFSETS, FOUR_ARM_OFFSETS), ids=("two-arms", "four-arms"))
def test_coupled_plan_avoids_blocked_direct_motion_and_executes_in_sync(offsets):
    pick, place = transfer_endpoints()
    start, goal = pick * len(offsets), place * len(offsets)
    collision = CellCollision(offsets)
    assert not collision.edge_free(start, goal)

    path = rrt_connect(start, goal, collision.edge_free)
    assert path[0] == start
    assert path[-1] == goal
    assert all(collision.edge_free(a, b) for a, b in zip(path, path[1:]))

    arms = joint_trajectories(path, offsets)
    arrivals = defaultdict(dict)
    for time, event, arm, index in replay(arms):
        if event == "passed":
            arrivals[index][arm] = time
    assert sorted(arrivals) == list(range(1, len(path)))
    for joint_point, arrivals_by_arm in arrivals.items():
        expected = arms["A"][0].nanoseconds[joint_point] / 1e9
        assert arrivals_by_arm == pytest.approx(dict.fromkeys(offsets, expected))


def test_facing_plan_resolves_incompatible_placement_by_retreating_b():
    arms, transfer, simultaneous_goal_valid, _ = plan_facing()
    assert not simultaneous_goal_valid
    assert arms["B"][0].positions[transfer] != arms["B"][0].positions[-1]
    assert arms["B"][0].positions[-1] == arms["B"][0].positions[0]
    assert arms["D"][0].positions[transfer] != arms["D"][0].positions[-1]
    assert replay(arms)[-1][0] == pytest.approx(arms["A"][0].duration)
