"""Compare first-path latency of serial and batched RRT-Connect on the ABB clamp."""

from argparse import ArgumentParser
from hashlib import sha256
import json
from math import ceil, dist
from statistics import median, quantiles
from time import perf_counter
from unittest.mock import patch

import cupy as cp

from socs.planning import BatchedRRTConnect, SerialRRTConnect
from socs.planning.rrt_connect import _Tree, interpolate
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS
from . import BVH_BOUNDS, create_collision_probe
from .benchmark_mesh import abb_input


class _CountQueries:
    def __init__(self, probe):
        self.probe = probe
        self.kinematics = probe.kinematics
        self.device = probe.device
        self.calls = 0
        self.poses = 0

    def check_joint_batch(self, poses, **modes):
        self.calls += 1
        self.poses += len(poses)
        return self.probe.check_joint_batch(poses, **modes)


def _verify_path(probe, path, resolution):
    samples = []
    for start, end in zip(path, path[1:]):
        largest_delta = max(abs(b - a) for a, b in zip(start, end, strict=True))
        segments = max(1, ceil(largest_delta / resolution))
        samples.extend(interpolate(start, end, i / segments) for i in range(segments + 1))
    return not any(probe.check_joint_batch(samples))


def _trial(probe, start, goal, variant, seed, iterations, resolution):
    batch, connect, nearest, nearest_threads = variant
    counted = _CountQueries(probe)
    if batch is None:
        planner = SerialRRTConnect(counted, limits=JOINT_LIMITS, edge_resolution=resolution)
    else:
        planner = BatchedRRTConnect(
            counted, limits=JOINT_LIMITS, batch_size=batch, edge_resolution=resolution,
            batch_connect=connect == "batched", nearest_backend=nearest,
            nearest_block_dim=nearest_threads if nearest_threads is not None else 64,
        )
    nearest_seconds = 0.0
    nearest_queries = 0
    nearest_calls = 0
    find_nearest = _Tree.nearest

    def timed_nearest(tree, targets):
        nonlocal nearest_seconds, nearest_queries, nearest_calls
        started = perf_counter()
        indices = find_nearest(tree, targets)
        nearest_seconds += perf_counter() - started
        nearest_queries += len(targets)
        nearest_calls += 1
        return indices

    with patch.object(_Tree, "nearest", timed_nearest):
        before = perf_counter()
        try:
            path = planner.solve(start, goal, seed=seed, iterations=iterations, shortcut_path=False)
        except RuntimeError as error:
            if not str(error).startswith("No path found within "):
                raise
            path = ()
        elapsed_ms = (perf_counter() - before) * 1000
    result = {
        "seed": seed, "batch": batch, "connect": connect, "nearest": nearest,
        "nearestBlockDim": nearest_threads,
        "elapsedMs": elapsed_ms, "found": bool(path), "nearestMs": nearest_seconds * 1000,
        "nearestCalls": nearest_calls, "nearestQueries": nearest_queries,
        "gpuCalls": counted.calls, "checkedPoses": counted.poses,
    }
    if path:
        if path[0] != start or path[-1] != goal:
            raise RuntimeError("Planner returned a path with incorrect endpoints.")
        result.update({
            "lengthRad": sum(dist(a, b) for a, b in zip(path, path[1:])),
            "waypoints": len(path),
            "pathSha256": sha256(repr(path).encode()).hexdigest(),
            "refinedValid": _verify_path(probe, path, resolution / 2),
        })
    return result


def _summarize(trials):
    successful = [trial for trial in trials if trial["found"]]
    result = {
        "batch": trials[0]["batch"], "connect": trials[0]["connect"], "nearest": trials[0]["nearest"],
        "nearestBlockDim": trials[0]["nearestBlockDim"],
        "successes": len(successful), "trials": len(trials),
        "refinedValid": sum(trial["refinedValid"] for trial in successful),
    }
    if successful:
        times = [trial["elapsedMs"] for trial in successful]
        result.update({
            "medianMs": median(times),
            "p95Ms": quantiles(times, n=100, method="inclusive")[94] if len(times) > 1 else times[0],
            "medianLengthRad": median(trial["lengthRad"] for trial in successful),
            "medianNearestMs": median(trial["nearestMs"] for trial in successful),
            "medianNearestCalls": median(trial["nearestCalls"] for trial in successful),
            "medianNearestQueries": median(trial["nearestQueries"] for trial in successful),
            "medianGpuCalls": median(trial["gpuCalls"] for trial in successful),
            "medianCheckedPoses": median(trial["checkedPoses"] for trial in successful),
        })
    return result


def measure(seeds, batches, iterations, connect_modes=("batched",), nearest_backends=("cpu",), *,
            nearest_threads=(64,), fk_threads=256, collision_threads=256, bvh_bounds="aabb"):
    resolution = 0.025
    scene, _, model, joint_angles = abb_input(True, with_kinematics=True)
    start, goal = joint_angles[0], joint_angles[-1]
    probe = create_collision_probe(scene, kinematics=model, fk_block_dim=fk_threads,
                                   collision_block_dim=collision_threads, bvh_bounds=bvh_bounds)
    warmup = BatchedRRTConnect(probe, limits=JOINT_LIMITS, edge_resolution=resolution)
    if warmup.edges_free(((start, start), (goal, goal), (start, goal))) != (True, True, False):
        raise RuntimeError("Benchmark requires clear endpoints and a blocked direct edge.")

    if "gpu" in nearest_backends:
        for threads in nearest_threads:
            gpu_warmup = BatchedRRTConnect(probe, limits=JOINT_LIMITS, nearest_backend="gpu",
                                          nearest_block_dim=threads)
            tree = gpu_warmup._make_tree(start)
            tree.add(0, goal)
            tree.nearest((start, goal))

    variants = [(None, "serial", "cpu", None)]
    variants.extend(
        (batch, connect, nearest, threads)
        for batch in batches for connect in connect_modes for nearest in nearest_backends
        for threads in (nearest_threads if nearest == "gpu" else (None,))
    )
    trials = {variant: [] for variant in variants}
    for index, seed in enumerate(seeds):
        offset = index % len(variants)
        for variant in variants[offset:] + variants[:offset]:
            trial = _trial(probe, start, goal, variant, seed, iterations, resolution)
            trials[variant].append(trial)
    return {
        "scene": scene["id"], "device": probe.device.name, "cupy": cp.__version__, "bvhBounds": bvh_bounds,
        "fkBlockDim": fk_threads, "collisionBlockDim": collision_threads,
        "edgeResolutionRad": resolution, "refinedResolutionRad": resolution / 2,
        "iterations": iterations, "seeds": list(seeds),
        "summary": [_summarize(trials[variant]) for variant in variants],
        "trials": [trial for variant in variants for trial in trials[variant]],
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--seeds", type=int, default=20)
    parser.add_argument("--batches", type=int, nargs="+", default=(1, 2, 4, 8, 16, 32, 64))
    parser.add_argument("--iterations", type=int, default=2500)
    parser.add_argument("--connect", choices=("batched", "serial", "both"), default="batched")
    parser.add_argument("--nearest", choices=("cpu", "gpu", "both"), default="cpu")
    parser.add_argument("--nearest-threads", type=int, nargs="+", default=(64,))
    parser.add_argument("--fk-threads", type=int, default=256)
    parser.add_argument("--bvh-bounds", choices=BVH_BOUNDS, default="aabb")
    parser.add_argument("--collision-threads", type=int, default=256)
    args = parser.parse_args()
    if min(args.seeds, args.iterations, *args.batches) < 1 or len(set(args.batches)) != len(args.batches):
        parser.error("Use positive counts and unique batch sizes.")
    block_dims = (*args.nearest_threads, args.fk_threads, args.collision_threads)
    if min(block_dims) < 1 or max(block_dims) > 1024 or len(set(args.nearest_threads)) != len(args.nearest_threads):
        parser.error("Use block dimensions from 1 to 1024 and unique nearest-neighbor sizes.")
    seeds = range(args.seed, args.seed + args.seeds)
    connect_modes = ("serial", "batched") if args.connect == "both" else (args.connect,)
    nearest_backends = ("cpu", "gpu") if args.nearest == "both" else (args.nearest,)
    print(json.dumps(measure(
        seeds, args.batches, args.iterations, connect_modes, nearest_backends,
        nearest_threads=args.nearest_threads, fk_threads=args.fk_threads, collision_threads=args.collision_threads, bvh_bounds=args.bvh_bounds,
    ), indent=2))


if __name__ == "__main__":
    main()
