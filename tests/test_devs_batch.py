import pytest

from socs.devs.batch import BatchResult, simulate_batch


def test_batch_respects_event_order_end_bound_and_passivity():
    assert simulate_batch([1, 2, float("inf")], [1, 2, 2], [0, 1, 2], end_time=3) == [
        BatchResult(1, 1, 3.0, False),
        BatchResult(2, 1, float("inf"), False),
        BatchResult(2, 0, float("inf"), False),
    ]


def test_batch_event_limit_only_reports_pending_events_before_end():
    assert simulate_batch([0, 1], [0, 1], [0, 1], end_time=3, max_events=2) == [
        BatchResult(0, 2, 0.0, True),
        BatchResult(1, 2, 3.0, False),
    ]


def test_cuda_batch_matches_cpu_across_blocks():
    cp = pytest.importorskip("cupy")
    try:
        device_count = cp.cuda.runtime.getDeviceCount()
    except cp.cuda.runtime.CUDARuntimeError as exc:
        pytest.skip(f"CUDA driver unavailable: {exc}")
    if not device_count:
        pytest.skip("No CUDA device")

    args = ([0, 1, 2, float("inf")], [0, 2, 3, 3], [0, 1, 2, 3] * 65 + [0])
    assert simulate_batch(*args, end_time=3, max_events=4, backend="cuda") == simulate_batch(
        *args, end_time=3, max_events=4
    )
