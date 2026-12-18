"""Benchmark CUDA BVH construction and intersection for five-pose robot sweeps."""

from argparse import ArgumentParser
from json import dumps
from pathlib import Path
from statistics import median
from time import perf_counter

import cupy as cp
import numpy as np

from socs.spatial import AABB
from socs.spatial.cuda_swept_bvh import CudaSweptBVH
from socs.spatial.cuda_swept_volume import CudaSweptVolume, SWEEP_BOUNDS

from .benchmark_cuda_layouts import pose_batch
from .cuda_layouts import ROBOT_TITLES, make_layout


def overlapping_boxes(a, b):
    return np.all((a[:, None, :, 0] <= b[None, :, :, 1]) &
                  (b[None, :, :, 0] <= a[:, None, :, 1]), axis=-1)


def separated_offset(a):
    extent = a[:, :, 1].max(axis=0) - a[:, :, 0].min(axis=0)
    for fraction in np.linspace(0.25, 0.99, 75):
        for direction in ((1, 1, 0), (1, -1, 0), (1, 1, 1), (1, -1, 1),
                          (1, 1, -1), (1, -1, -1)):
            shift = extent * fraction * direction
            if not overlapping_boxes(a, a + shift[:, None]).any():
                return shift
    raise RuntimeError("Could not find a clear pair with overlapping root AABBs.")


def measure(robot, rounds):
    scene, model, display, witnesses = make_layout(robot, 1)
    path = pose_batch(model, display, witnesses, 1)
    boxes = {}
    for link in scene["robots"][0]["links"]:
        points = np.asarray(link["triangles"]).reshape(-1, 3)
        boxes[link["id"]] = AABB(points.min(axis=0), points.max(axis=0))
    solvers = [CudaSweptVolume(model, boxes, bounds=mode) for mode in SWEEP_BOUNDS]
    left = [solver.compute(path) for solver in solvers]
    aabbs = left[0].get().reshape(-1, 3, 2)
    offsets = {"overlap": np.array((0.01, 0.01, 0.)), "clear_root_overlap": separated_offset(aabbs)}
    engine = CudaSweptBVH()
    rows = []
    for name, shift in offsets.items():
        expected = bool(overlapping_boxes(aabbs, aabbs + shift[:, None]).any())
        rhs = [parts + cp.asarray(np.asarray(solver.directions) @ shift)[:, None]
               for parts, solver in zip(left, solvers, strict=True)]
        trees = [(engine.build(a), engine.build(b)) for a, b in zip(left, rhs, strict=True)]
        reference = [engine.query(*pair) for pair in trees]
        if any(r.intersects != expected for r in reference):
            raise RuntimeError(f"Unexpected intersection verdict for {robot}, {name}")
        samples = [{"build_both_ms": [], "query_ms": []} for _ in solvers]
        for repeat in range(rounds):
            for i in (range(2) if repeat % 2 == 0 else (1, 0)):
                before = perf_counter()
                pair = engine.build(left[i]), engine.build(rhs[i])
                cp.cuda.get_current_stream().synchronize()
                build_done = perf_counter()
                verdict = engine.query(*pair)
                query_done = perf_counter()
                if verdict != reference[i]:
                    raise RuntimeError("Unstable BVH query result.")
                samples[i]["build_both_ms"].append((build_done-before)*1000)
                samples[i]["query_ms"].append((query_done-build_done)*1000)
        for i, solver in enumerate(solvers):
            rows.append({
                "robot": ROBOT_TITLES[robot], "scenario": name, "bounds": solver.bounds,
                "translation_m": shift.tolist(), "poses": len(path), "leaves_per_bvh": len(aabbs),
                "intersects": reference[i].intersects, "node_pairs": reference[i].node_pairs,
                "leaf_pairs": reference[i].leaf_pairs, "rounds": rounds,
                "device": cp.cuda.runtime.getDeviceProperties(0)["name"].decode(),
                "median_ms": {key: median(values) for key, values in samples[i].items()},
                "samples_ms": samples[i],
            })
    return rows


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=50)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("Use a positive round count.")
    rows = [row for robot in ROBOT_TITLES for row in measure(robot, args.rounds)]
    if args.output:
        args.output.write_text(dumps(rows, indent=2)+"\n", encoding="utf-8")
    print(dumps([{k: v for k, v in row.items() if k != "samples_ms"} for row in rows], indent=2))


if __name__ == "__main__":
    main()
