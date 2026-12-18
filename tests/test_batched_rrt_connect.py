import pytest

from socs.planning import BatchedRRTConnect, SerialRRTConnect, rrt_connect
from socs.planning.rrt_connect import _Tree


class BoxProbe:
    def __init__(self):
        self.calls = []

    def check_joint_batch(self, poses):
        self.calls.append(tuple(poses))
        return [[("robot", "box")] if abs(x) <= 0.20 and abs(y) <= 0.35 else [] for x, y in poses]


LIMITS = ((-1.0, 1.0), (-1.0, 1.0))
START = (-0.9, 0.0)
GOAL = (0.9, 0.0)


def test_edges_keep_order_and_include_endpoints_across_pose_chunks():
    probe = BoxProbe()
    planner = BatchedRRTConnect(probe, limits=LIMITS, edge_resolution=0.2, pose_batch_size=4)
    assert planner.edges_free([
        (START, GOAL),
        ((-0.9, 0.7), (0.9, 0.7)),
        ((-0.8, 0.0), (0.0, 0.0)),
        ((0.0, 0.0), (0.0, 0.0)),
    ]) == (False, True, False, False)
    assert all(len(poses) <= 4 for poses in probe.calls)


def test_deadline_stops_before_start_or_after_in_flight_collision_batch(monkeypatch):
    probe = BoxProbe()
    planner = BatchedRRTConnect(probe, limits=LIMITS, pose_batch_size=2)
    ticks = iter((1.0, 0.0, 0.0, 1.0))
    monkeypatch.setattr("socs.planning._joint_edge_planner.perf_counter", lambda: next(ticks))
    with pytest.raises(TimeoutError):
        planner.solve(START, GOAL, deadline=1.0)
    assert probe.calls == []
    with pytest.raises(TimeoutError):
        planner.edges_free([(START, GOAL)], deadline=1.0)
    assert len(probe.calls) == 1


def test_single_candidate_matches_serial_path_and_batch_finds_free_detour():
    probe = BoxProbe()
    single = BatchedRRTConnect(probe, limits=LIMITS, edge_resolution=0.05, batch_size=1)
    assert single.solve(START, GOAL, seed=7) == rrt_connect(
        START, GOAL, single.edge_free, seed=7, limits=LIMITS
    )
    raw = single.solve(START, GOAL, seed=7, shortcut_path=False)
    assert raw == rrt_connect(START, GOAL, single.edge_free, seed=7, limits=LIMITS, shortcut_path=False)
    serial = SerialRRTConnect(probe, limits=LIMITS, edge_resolution=0.05)
    assert serial.solve(START, GOAL, seed=7, shortcut_path=False) == raw
    assert len(raw) > 2
    probe.calls.clear()
    batch = BatchedRRTConnect(probe, limits=LIMITS, edge_resolution=0.05, batch_size=16)
    path = batch.solve(START, GOAL, seed=7)
    # The direct edge uses 37 samples; a larger query contains multiple candidates.
    assert max(len(poses) for poses in probe.calls) > 37
    assert path[0] == START and path[-1] == GOAL
    assert all(batch.edges_free(zip(path, path[1:])))


def test_connect_checks_multiple_edges_together_and_inserts_only_free_edges():
    probe = BoxProbe()
    planner = BatchedRRTConnect(probe, limits=LIMITS, step=2.0, edge_resolution=0.1)
    first = _Tree(GOAL)
    clear_target = (-0.6, 0.6)
    index = first.add(0, clear_target)
    second = _Tree(START)

    assert planner._connect_batch(first, second, (0, index), planner.edges_free) == (index, 1)
    assert second.nodes == [START, clear_target]
    assert second.parents == [-1, 0]
    assert len(probe.calls) == 1
    poses = probe.calls[0]
    assert GOAL in poses and clear_target in poses


@pytest.mark.parametrize("block_dim", (32, 64, 128, 256))
def test_warp_nearest_preserves_ties_and_finds_new_nodes_after_growth(block_dim):
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("CUDA is unavailable")
    from socs.planning._warp_nearest import WarpNearest

    root = (100.0, 0.0)
    warp = _Tree(root, WarpNearest(2, "cuda:0", block_dim=block_dim))
    cpu = _Tree(root)
    for index in range(1, 270):
        node = (-1.0, 0.0) if index == 2 else (1.0, 0.0) if index == 65 else (100.0 + index, 0.0)
        warp.add(0, node)
        cpu.add(0, node)
        if index in (4, 33, 63, 64, 66, 129, 257, 269):
            targets = ((0.0, 0.0), node)
            assert warp.nearest(targets) == cpu.nearest(targets)
    assert warp.nearest(((0.0, 0.0),)) == (2,)
    assert warp.nearest(()) == ()
