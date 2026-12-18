"""Compare flat candidate enumeration and articulated AABB pruning on CUDA."""

from argparse import ArgumentParser
from itertools import product
from json import dumps
from pathlib import Path
from statistics import median
from time import perf_counter

import numpy as np

from socs.collision_probe import ArticulatedBVHCollisionProbe, CudaCollisionProbe

from .benchmark_cuda_layouts import pose_batch
from .cuda_layouts import ROBOT_TITLES, make_layout


class TimedModule:
    """Record CUDA events around each measured kernel on the query stream."""

    KERNELS = {
        "link_world_bounds": "linkAabb",
        "refit_hierarchy": "hierarchyRefit",
        "flat_aabb_pairs": "candidateFilter",
        "hierarchy_pairs": "candidateFilter",
        "relative_active_meshes": "relativeTransforms",
        "collide_active_pairs": "triangleQueries",
    }

    def __init__(self, module, cupy):
        self.module = module
        self.cupy = cupy
        self.events = {}

    def get_function(self, name):
        kernel = self.module.get_function(name)
        if name not in self.KERNELS:
            return kernel
        start, end = self.events[self.KERNELS[name]]

        def launch(*args):
            start.record()
            kernel(*args)
            end.record()

        return launch

    def sample(self, probe, poses, expected):
        with probe._context:
            self.events = {stage: (self.cupy.cuda.Event(), self.cupy.cuda.Event())
                           for stage in set(self.KERNELS.values())}
            if not isinstance(probe, ArticulatedBVHCollisionProbe):
                del self.events["hierarchyRefit"]
            if probe.check_joint_batch(poses) != expected:
                raise RuntimeError("CUDA event profiling changed the collision pairs.")
            return {stage: self.cupy.cuda.get_elapsed_time(start, end)
                    for stage, (start, end) in self.events.items()}


def measure(robot, arm_count, rounds, profile_stages=False):
    scene, model, display, witnesses = make_layout(robot, arm_count)
    poses = pose_batch(model, display, witnesses, arm_count)
    flat = CudaCollisionProbe(scene, kinematics=model)
    hierarchy = ArticulatedBVHCollisionProbe(scene, kinematics=model)
    expected = flat.check_joint_batch(poses)
    if hierarchy.check_joint_batch(poses) != expected:
        raise RuntimeError(f"Collision pairs disagree for {scene['id']}")
    samples = {name: [] for name in ("flat", "articulated")}
    probes = (("flat", flat), ("articulated", hierarchy))
    for repeat in range(rounds):
        for name, probe in (probes if repeat % 2 == 0 else probes[::-1]):
            start = perf_counter()
            result = probe.check_joint_batch(poses)
            samples[name].append((perf_counter() - start) * 1000)
            if result != expected:
                raise RuntimeError(f"Collision pairs changed for {scene['id']} on {name}")
    active = {}
    triangle_tasks = {}
    for name, probe in probes:
        count = int(probe._active_count.get()[0])
        ids = probe._active_pairs[:count].get()
        active[name] = np.sort(ids)
        triangle_tasks[name] = int(np.sum(probe._source_triangle_counts[ids % len(probe._pairs)],
                                          dtype=np.int64))
    if not np.array_equal(active["flat"], active["articulated"]):
        raise RuntimeError(f"AABB candidates disagree for {scene['id']}")
    flat_ms, articulated_ms = (median(samples[name]) for name, _ in probes)
    row = {
        "scene": scene["id"], "device": flat.device.name, "poses": len(poses), "rounds": rounds,
        "bounds": "aabb", "flatMedianMs": flat_ms, "articulatedMedianMs": articulated_ms,
        "speedup": flat_ms / articulated_ms, "eligiblePosePairs": len(poses) * len(flat._pairs),
        "flatPosePairs": len(active["flat"]), "articulatedPosePairs": len(active["articulated"]),
        "flatTriangleTasks": triangle_tasks["flat"], "articulatedTriangleTasks": triangle_tasks["articulated"],
        "collisionPoses": sum(map(bool, expected)), "collisionPairs": sum(map(len, expected)),
        "pairsByPose": expected, "samplesMs": samples,
    }
    if profile_stages:
        import cupy as cp

        profilers = {name: TimedModule(probe._module, cp) for name, probe in probes}
        stage_samples = {name: [] for name, _ in probes}
        try:
            for name, probe in probes:
                probe._module = profilers[name]
            for repeat in range(rounds):
                for name, probe in (probes if repeat % 2 == 0 else probes[::-1]):
                    stage_samples[name].append(profilers[name].sample(probe, poses, expected))
        finally:
            for name, probe in probes:
                probe._module = profilers[name].module
        row["stageSamplesMs"] = stage_samples
        row["stageMedianMs"] = {
            name: {stage: median(sample[stage] for sample in runs) for stage in runs[0]}
            for name, runs in stage_samples.items()
        }
    return row


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=15)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--profile-stages", action="store_true")
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    rows = []
    for robot, count in product(ROBOT_TITLES, (1, 10)):
        rows.append(measure(robot, count, args.rounds, args.profile_stages))
        print(dumps({key: value for key, value in rows[-1].items()
                     if key not in ("samplesMs", "pairsByPose", "stageSamplesMs")}),
              flush=True)
        if args.output:
            args.output.write_text(dumps(rows, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
