"""Replay batched collision queries from independent ABB IRB 120 weld transfers."""

from argparse import ArgumentParser, ArgumentTypeError
from importlib import import_module
from math import ceil, radians
from random import Random
from statistics import median
from time import perf_counter

from examples.MultiArmCell.coupled_rrt import rrt_connect
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS

from .abb_inspection import tool_down
from .rrt_fixture_demo import ANGLE_RESOLUTION, FixtureScene


def collect_queries(scene, count, seed):
    """Capture real RRT-Connect edge checks from seeded weld transfers."""
    rng = Random(seed)
    edges = []
    plans = 0

    def record(start, goal):
        verdict = scene.edge_free(start, goal)
        if start != goal:
            edges.append((start, goal))
        return verdict

    while len(edges) < count:
        # Each request varies the positions of the two weld approach points.
        start = tool_down(radians(rng.uniform(-41, -31)),
                          rng.uniform(.415, .445), rng.uniform(.235, .255))
        goal = tool_down(radians(rng.uniform(31, 41)),
                         rng.uniform(.415, .445), rng.uniform(.235, .255))
        rrt_connect(start, goal, record, limits=JOINT_LIMITS, seed=rng.randrange(2**32))
        plans += 1
    return tuple(edges[:count]), plans


def cpu_checker(scene):
    """Create the CPU baseline with a fresh pose cache for each batch."""
    def check(q_from, q_to):
        scene.pose_free.cache_clear()
        return tuple(scene.edge_free(start, goal) for start, goal in zip(q_from, q_to, strict=True))

    return check


def benchmark(check, q_from, q_to, repeats):
    # Materialize host results so the measured duration includes result collection.
    result = tuple(check(q_from, q_to))
    durations = []
    for _ in range(repeats):
        before = perf_counter()
        result = tuple(check(q_from, q_to))
        durations.append(perf_counter() - before)
    return result, median(durations)


def batch_sizes(value):
    try:
        sizes = tuple(int(item) for item in value.split(","))
    except ValueError as error:
        raise ArgumentTypeError("Use comma-separated positive integers.") from error
    if not sizes or any(size < 1 for size in sizes):
        raise ArgumentTypeError("Use comma-separated positive integers.")
    return sizes


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--sizes", type=batch_sizes, default=(1, 16, 64, 256, 1024))
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument(
        "--backend", metavar="MODULE:FACTORY",
        help="Optional comparison factory taking FixtureScene and returning check(q_from, q_to).",
    )
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("--repeats must be positive.")
    factory = None
    if args.backend:
        module, separator, attribute = args.backend.partition(":")
        if not module or not separator or not attribute:
            parser.error("--backend must be MODULE:FACTORY.")
        factory = getattr(import_module(module), attribute)

    scene = FixtureScene("detour")
    edges, plans = collect_queries(scene, max(args.sizes), args.seed)
    q_from, q_to = zip(*edges)
    cpu = cpu_checker(scene)
    print(f"Recorded {len(edges)} edge queries from {plans} ABB transfers (seed {args.seed}).")
    print(f"Median of {args.repeats} runs per batch. CPU pose cache starts empty for each batch.")
    if factory is not None:
        before = perf_counter()
        backend = factory(scene)
        print(f"Backend setup: {perf_counter() - before:.3f} s")
    header = " Edges  Pose samples*  Clear  Blocked     CPU ms   CPU edges/s"
    if factory is not None:
        header += "  Backend ms  Backend edges/s  Speedup"
    print(header)
    for size in args.sizes:
        starts, goals = q_from[:size], q_to[:size]
        budget = sum(
            1 + max(1, ceil(max(abs(b - a) for a, b in zip(start, goal)) / ANGLE_RESOLUTION))
            for start, goal in zip(starts, goals)
        )
        expected, cpu_seconds = benchmark(cpu, starts, goals, args.repeats)
        clear = sum(expected)
        row = (f"{size:6}  {budget:13}  {clear:5}  {size-clear:7}"
               f"  {1000*cpu_seconds:9.3f}  {size/cpu_seconds:12.0f}")
        if factory is not None:
            actual, seconds = benchmark(backend, starts, goals, args.repeats)
            if len(actual) != size:
                raise RuntimeError(f"Expected {size} backend results, got {len(actual)}.")
            for index, (cpu_clear, backend_clear) in enumerate(zip(expected, actual, strict=True)):
                if cpu_clear != backend_clear:
                    raise RuntimeError(
                        f"Batch {size}, edge {index}: CPU={cpu_clear}, backend={backend_clear}, "
                        f"start={starts[index]}, goal={goals[index]}"
                    )
            row += f"  {1000*seconds:10.3f}  {size/seconds:15.0f}  {cpu_seconds/seconds:6.2f}x"
        print(row)
    print("* Maximum before early collision exits or CPU cache hits.")


if __name__ == "__main__":
    main()
