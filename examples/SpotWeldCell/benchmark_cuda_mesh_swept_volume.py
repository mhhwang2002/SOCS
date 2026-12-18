"""Measure error-controlled swept meshes on the five-pose robot paths."""

from argparse import ArgumentParser
from json import dumps
from pathlib import Path
from statistics import median
from time import perf_counter

import cupy as cp

from socs.spatial.cuda_mesh_swept_volume import CudaMeshSweptVolume

from .benchmark_cuda_layouts import pose_batch
from .cuda_layouts import ROBOT_TITLES, make_layout


def measure(robot, tolerance, rounds):
    scene, model, display, witnesses = make_layout(robot, 1)
    path = pose_batch(model, display, witnesses, 1)
    meshes = {link["id"]: link["triangles"] for link in scene["robots"][0]["links"]}
    sweeper = CudaMeshSweptVolume(model, meshes)
    stream = cp.cuda.get_current_stream()
    sweep = sweeper.compute(path, tolerance=tolerance)
    stream.synchronize()
    samples = []
    for _ in range(rounds):
        before = perf_counter()
        sweep = sweeper.compute(path, tolerance=tolerance)
        stream.synchronize()
        samples.append((perf_counter()-before)*1000)
    triangles = sum(len(link.triangles) for link in sweep.links.values())
    deviation = max(float(link.deviation.max()) for link in sweep.links.values())
    if deviation > tolerance or len(sweep.path) != sum(sweep.subdivisions)+1:
        raise RuntimeError("Invalid sweep refinement.")
    # Materialize one interval to verify the indexed endpoint mesh yields the cell format.
    for link in sweep.links.values():
        if link.cell_faces(0).shape != (len(link.triangles), 3, 4, 3, 3):
            raise RuntimeError("Invalid cell face layout.")
    return {
        "robot": ROBOT_TITLES[robot],
        "device": cp.cuda.runtime.getDeviceProperties(0)["name"].decode(),
        "input_poses": len(path), "tolerance_m": tolerance, "max_deviation_m": deviation,
        "subdivisions": sweep.subdivisions, "source_triangles": triangles,
        "implicit_tetrahedra": 3 * triangles * sum(sweep.subdivisions),
        "vertex_snapshots_bytes": sum(link.vertices.nbytes for link in sweep.links.values()),
        "median_ms": median(samples), "samples_ms": samples,
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--tolerances", nargs="+", type=float, default=(0.01, 0.005))
    parser.add_argument("--rounds", type=int, default=30)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("Use a positive round count.")
    rows = [measure(robot, tolerance, args.rounds)
            for robot in ROBOT_TITLES for tolerance in args.tolerances]
    if args.output:
        args.output.write_text(dumps(rows, indent=2)+"\n", encoding="utf-8")
    print(dumps([{k: v for k, v in row.items() if k != "samples_ms"} for row in rows], indent=2))


if __name__ == "__main__":
    main()
