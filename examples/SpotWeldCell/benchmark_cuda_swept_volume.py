"""Measure CUDA swept bounds over five-pose ABB IRB 120 and Franka Panda paths."""

from argparse import ArgumentParser
from itertools import product
from json import dumps
from pathlib import Path
from statistics import median
from time import perf_counter

import cupy as cp
import numpy as np

from socs.spatial import AABB
from socs.spatial.cuda_swept_volume import CudaSweptVolume, SWEEP_BOUNDS

from .benchmark_cuda_layouts import pose_batch
from .cuda_layouts import ROBOT_TITLES, make_layout


def measure(robot, rounds):
    scene, model, display, witnesses = make_layout(robot, 1)
    path = pose_batch(model, display, witnesses, 1)
    boxes = {}
    for link in scene["robots"][0]["links"]:
        points = np.asarray(link["triangles"]).reshape(-1, 3)
        boxes[link["id"]] = AABB(points.min(axis=0), points.max(axis=0))
    solvers = [CudaSweptVolume(model, boxes, bounds=mode) for mode in SWEEP_BOUNDS]
    bounds = [solver.compute(path).get() for solver in solvers]
    np.testing.assert_allclose(bounds[0], bounds[1][:, :, :3], rtol=0, atol=1e-12)
    # Verify all eight source-box corners over each segment with independent CPU FK.
    ratios = np.linspace(0, 1, 101)
    for i, (start, end) in enumerate(zip(path, path[1:])):
        r, p = model.world_frames(np.asarray(start) + ratios[:, None] * np.subtract(end, start))
        for j, (name, box) in enumerate(boxes.items()):
            frame = model.indices[name]
            corners = np.asarray(list(product(*zip(box.lower, box.upper))))
            world = corners @ r[:, frame].transpose(0, 2, 1) + p[:, frame, None, :]
            for solver, result in zip(solvers, bounds, strict=True):
                projection = world @ np.asarray(solver.directions).T
                low, high = result[i, j].T
                if np.any(projection < low) or np.any(projection > high):
                    raise RuntimeError(f"Sweep containment failed for {robot}, {name}, {solver.bounds}")

    samples = {solver.bounds: [] for solver in solvers}
    for repeat in range(rounds):
        for solver in (solvers if repeat % 2 == 0 else solvers[::-1]):
            before = perf_counter()
            result = solver.compute(path).get()
            samples[solver.bounds].append((perf_counter() - before) * 1000)
            np.testing.assert_array_equal(result, bounds[SWEEP_BOUNDS.index(solver.bounds)])
    return {
        "robot": ROBOT_TITLES[robot], "device": cp.cuda.runtime.getDeviceProperties(0)["name"].decode(),
        "poses": len(path), "segments": len(path)-1, "links": len(boxes), "rounds": rounds,
        "median_ms": {mode: median(values) for mode, values in samples.items()},
        "samples_ms": samples, "joint_path": path, "cpu_containment_samples_per_segment": len(ratios),
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=100)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("Use a positive round count.")
    rows = [measure(robot, args.rounds) for robot in ROBOT_TITLES]
    if args.output:
        args.output.write_text(dumps(rows, indent=2) + "\n", encoding="utf-8")
    print(dumps([{k: v for k, v in row.items() if k != "samples_ms"} for row in rows], indent=2))


if __name__ == "__main__":
    main()
