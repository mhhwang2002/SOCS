"""Run independent, autonomous finite-state DEVS replications."""

from collections.abc import Iterable
from dataclasses import dataclass
from functools import cache
from math import isfinite, isnan
from numbers import Integral, Real


@dataclass(frozen=True)
class BatchResult:
    state: int
    internal_events: int
    next_event_time: float
    event_limit_reached: bool


def simulate_batch(
    time_advances: Iterable[float],
    next_states: Iterable[int],
    initial_states: Iterable[int],
    *,
    end_time: float,
    max_events: int = 100_000,
    backend: str = "cpu",
) -> list[BatchResult]:
    """Simulate each initial state from time zero up to the exclusive end time.

    States index both tables. Positive infinity makes a state passive.
    Results follow input order. The event limit bounds zero-time cycles
    and is reported only if another event is due before the end time.
    """
    advances = tuple(time_advances)
    transitions = tuple(next_states)
    initial = tuple(initial_states)
    if backend not in ("cpu", "cuda"):
        raise ValueError("backend must be 'cpu' or 'cuda'.")
    if not isinstance(end_time, Real) or not isfinite(end_time) or end_time < 0:
        raise ValueError("end_time must be finite and non-negative.")
    if type(max_events) is not int or not 0 < max_events <= 2**31 - 1:
        raise ValueError("max_events must be a positive signed 32-bit integer.")
    if not advances or len(advances) != len(transitions) or len(advances) > 2**31:
        raise ValueError("The state tables must have the same nonzero size (at most 2**31).")
    if any(not isinstance(value, Real) or isnan(value) or value < 0 for value in advances):
        raise ValueError("Time advances must be non-negative real numbers.")
    for states in (transitions, initial):
        if any(not isinstance(state, Integral) or not 0 <= state < len(advances) for state in states):
            raise ValueError("State indices must be integers within the state tables.")

    end_time = float(end_time)
    advances = tuple(map(float, advances))
    transitions = tuple(map(int, transitions))
    initial = tuple(map(int, initial))
    if not initial:
        return []
    if backend == "cuda":
        return _simulate_cuda(advances, transitions, initial, end_time, max_events)

    results = []
    for state in initial:
        count = 0
        next_time = advances[state]
        while next_time < end_time and count < max_events:
            state = transitions[state]
            next_time += advances[state]
            count += 1
        results.append(BatchResult(state, count, next_time, next_time < end_time))
    return results


@cache
def _cuda_kernel():
    try:
        import cupy as cp
    except ModuleNotFoundError as exc:
        if exc.name != "cupy":
            raise
        raise RuntimeError("The CUDA backend requires the socs[cuda] extra.") from exc

    return cp, cp.RawKernel(
        r"""
        extern "C" __global__
        void simulate(
            const double* advances, const int* transitions, int* states,
            int* counts, double* next_times, long long size,
            double end_time, int max_events
        ) {
            const long long index = static_cast<long long>(blockIdx.x) * blockDim.x + threadIdx.x;
            if (index >= size) return;

            int state = states[index];
            int count = 0;
            double next_time = advances[state];
            while (next_time < end_time && count < max_events) {
                state = transitions[state];
                next_time += advances[state];
                ++count;
            }
            states[index] = state;
            counts[index] = count;
            next_times[index] = next_time;
        }
        """,
        "simulate",
        options=("--ftz=false",),
    )


def _simulate_cuda(advances, transitions, initial, end_time, max_events):
    cp, kernel = _cuda_kernel()
    from numpy import float64, int32, int64

    device_advances = cp.asarray(advances, dtype=cp.float64)
    device_transitions = cp.asarray(transitions, dtype=cp.int32)
    states = cp.asarray(initial, dtype=cp.int32)
    size = len(initial)
    counts = cp.empty(size, dtype=cp.int32)
    next_times = cp.empty(size, dtype=cp.float64)
    threads = 128
    kernel(
        ((size + threads - 1) // threads,),
        (threads,),
        (
            device_advances,
            device_transitions,
            states,
            counts,
            next_times,
            int64(size),
            float64(end_time),
            int32(max_events),
        ),
    )
    return [
        BatchResult(state, count, next_time, next_time < end_time)
        for state, count, next_time in zip(
            states.get().tolist(), counts.get().tolist(), next_times.get().tolist(), strict=True
        )
    ]
