"""Stop-tolerant path progress limits."""

import pytest

from socs.planning.untimed_multi_robot_planner import _passage_limits


def test_later_interference_blocks_early_permission():
    # B must not cross a blocked edge to reach a clear one beyond it.
    conflicts = {(2, 1), (3, 3)}
    assert _passage_limits(4, 4, lambda i, j: any(a >= i and b == j for a, b in conflicts)) == (1, 1, 1, 3, 4)


def test_parked_arm_and_free_passage():
    assert _passage_limits(3, 3, lambda i, j: j == 0) == (0,)*4
    assert _passage_limits(3, 3, lambda i, j: False) == (3,)*4


def test_waypoint_permissions_and_rounding():
    from dataclasses import asdict
    from socs.planning import MotionCompleted, UntimedWaypoint, YieldProgress
    from socs.planning._untimed_waypoints import passage_waypoints

    grid = tuple((i/100,) for i in range(101))
    for arm in (0, 1):
        progress = YieldProgress(arm, grid, grid, (85,)*57 + (100,)*44)
        routes = passage_waypoints(progress, (2.,))
        a, b = routes[arm], routes[1-arm]
        assert a[1].pose == (.57,) and not a[1].wait and a[1].rounding == 5
        assert b[1].pose == (.85,) and b[1].wait and b[1].rounding == 0
        assert a[1].emit == b[1].wait_for == MotionCompleted(arm, 1)
        assert a[2].wait_for == b[2].emit == MotionCompleted(1-arm, 2)
        assert all({"wait", "rounding"} <= asdict(p).keys() for p in (*a, *b))
        with pytest.raises(ValueError):
            UntimedWaypoint((0.,), rounding=5, wait_for=a[1].emit)

