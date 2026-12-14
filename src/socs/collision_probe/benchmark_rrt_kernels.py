"""Sweep Warp FK and collision launch sizes on the ABB clamp."""

from argparse import ArgumentParser
from hashlib import sha256
from itertools import product
import json
from statistics import median

import warp as wp

from socs.planning import BatchedRRTConnect
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS
from . import create_collision_probe
from .benchmark_mesh import abb_input
from .benchmark_rrt import _summarize, _trial


_BATCH = 4
_RESOLUTION = 0.025
_VARIANT = (_BATCH, "batched", "cpu", None)
_KERNELS = {
    "fk": ("forward_kinematics",),
    "relative": ("relative_boxes", "relative_meshes"),
    "collision": ("intersect_box_pairs", "intersect_mesh_pairs"),
}


def _profile(planner, start, goal, seed, iterations, expected_path):
    wp.timing_begin(wp.TIMING_KERNEL)
    try:
        path = planner.solve(start, goal, seed=seed, iterations=iterations, shortcut_path=False)
    finally:
        activities = wp.timing_end()
    if sha256(repr(path).encode()).hexdigest() != expected_path:
        raise RuntimeError("Profiling changed the planned path.")
    durations = {}
    for name, aliases in _KERNELS.items():
        matching = [activity.elapsed for activity in activities if any(alias in activity.name for alias in aliases)]
        if not matching:
            raise RuntimeError(f"No CUDA timing records for {name}: {set(item.name for item in activities)}")
        durations[name] = sum(matching)
    return durations


def measure(fk_sizes, collision_sizes, seeds, iterations):
    scene, _, model, angles = abb_input(True, with_kinematics=True)
    start, goal = angles[0], angles[-1]
    variants = list(product(fk_sizes, collision_sizes))
    trials = {variant: [] for variant in variants}
    probes, planners = {}, {}
    for fk, collision in variants:
        key = fk, collision
        probe = create_collision_probe(scene, kinematics=model, fk_block_dim=fk, collision_block_dim=collision)
        planner = BatchedRRTConnect(probe, limits=JOINT_LIMITS, batch_size=_BATCH, edge_resolution=_RESOLUTION)
        if planner.edges_free(((start, start), (goal, goal), (start, goal))) != (True, True, False):
            raise RuntimeError("Benchmark requires clear endpoints and a blocked direct edge.")
        probes[key], planners[key] = probe, planner

    for index, seed in enumerate(seeds):
        offset = index % len(variants)
        for key in variants[offset:] + variants[:offset]:
            trial = _trial(probes[key], start, goal, _VARIANT, seed, iterations, _RESOLUTION)
            trial.update({"fkBlockDim": key[0], "collisionBlockDim": key[1]})
            trials[key].append(trial)

    # Collect device activity only after finishing the uninstrumented wall-time runs.
    summary = []
    for key, runs in trials.items():
        for trial in runs:
            if trial["found"]:
                trial["kernelMs"] = _profile(planners[key], start, goal, trial["seed"],
                                             iterations, trial["pathSha256"])
        stats = _summarize(runs)
        stats.update({"fkBlockDim": key[0], "collisionBlockDim": key[1]})
        if stats["successes"]:
            stats["medianKernelMs"] = {name: median(r["kernelMs"][name] for r in runs if r["found"])
                                       for name in _KERNELS}
        summary.append(stats)

    return {
        "scene": scene["id"], "warp": wp.__version__, "device": probes[variants[0]].device.name,
        "seeds": list(seeds), "iterations": iterations, "edgeResolutionRad": _RESOLUTION,
        "summary": summary, "trials": [trial for runs in trials.values() for trial in runs],
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--seeds", type=int, default=20)
    parser.add_argument("--iterations", type=int, default=2500)
    parser.add_argument("--fk-threads", type=int, nargs="+", default=(64, 128, 256, 512))
    parser.add_argument("--collision-threads", type=int, nargs="+", default=(64, 128, 256, 512))
    args = parser.parse_args()
    if args.seeds < 1 or args.iterations < 1:
        parser.error("Use positive seed and iteration counts.")
    for sizes in (args.fk_threads, args.collision_threads):
        if min(sizes) < 1 or max(sizes) > 1024 or len(set(sizes)) != len(sizes):
            parser.error("Use unique block dimensions from 1 to 1024.")
    wp.config.log_level = wp.LOG_ERROR
    print(json.dumps(measure(args.fk_threads, args.collision_threads,
                             range(args.seed, args.seed + args.seeds), args.iterations), indent=2))


if __name__ == "__main__":
    main()
