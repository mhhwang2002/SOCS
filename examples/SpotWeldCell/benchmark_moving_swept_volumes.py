"""Compare swept-volume classifiers on two independently moving robot paths."""

from argparse import ArgumentParser
from dataclasses import replace
from itertools import combinations, product
from json import dumps
from pathlib import Path
from statistics import median
from time import perf_counter

import cupy as cp
import numpy as np

from socs.collision_probe import CudaCollisionProbe
from socs.collision_probe.kinematics import KinematicModel
from socs.spatial import AABB
from socs.spatial.cuda_mesh_swept_volume import CudaMeshSweptVolume
from socs.spatial.cuda_swept_bvh import CudaSweptBVH
from socs.spatial.cuda_swept_volume import CudaSweptVolume

from .cuda_layouts import _mount, _template


PLACEMENTS = ((0.6, 0.0, 0.0), (0.85, 0.45, 0.0), (1.15, -0.35, 0.0),
              (1.45, 0.6, 0.0), (1.8, -0.75, 0.0), (3.3, 1.6, 0.0), (1.9, 2.1, 0.0))
GRID = {"origin": (-3., -3., -1.), "pitch": 0.025, "shape": (320, 260, 140)}
TOLERANCE = 0.005


def robot_input(robot, yaw):
    links, frames, neutral, _ = _template(robot)
    links, frames, _ = _mount(links, frames, robot, (0., 0., 0.), yaw)
    model = KinematicModel(frames)
    path = np.asarray([(np.deg2rad(a), *neutral[1:]) for a in (0, -135, -45, 45, 135)])
    meshes = {link["id"]: link["triangles"] for link in links}
    boxes = {}
    for name, mesh in meshes.items():
        vertices = np.asarray(mesh).reshape(-1, 3)
        boxes[name] = AABB(vertices.min(axis=0), vertices.max(axis=0))
    return links, model, path, meshes, boxes


def scene_witness(inputs, probe, offset):
    separate = []
    for links, model, path, _, _ in inputs:
        poses = np.empty((2*len(path)-1, path.shape[1]))
        poses[::2] = path
        poses[1::2] = (path[:-1]+path[1:])/2
        separate.append(model.transforms(poses, (link["id"] for link in links)))
    for pose in separate[1]:
        for frame in pose.values():
            frame["origin"] = frame["origin"] + offset
    transforms = [{**a, **b} for a, b in product(*separate)]
    return any(probe.check_transform_batch(transforms))


def measure(offset, rounds):
    inputs = (robot_input("abb", 0.), robot_input("panda", np.pi))
    bvh = CudaSweptBVH()
    sweep = {
        bounds: [CudaSweptVolume(model, boxes, bounds=bounds)
                 for _, model, _, _, boxes in inputs]
        for bounds in ("aabb", "26-dop")
    }
    mesh = [CudaMeshSweptVolume(model, meshes) for _, model, _, meshes, _ in inputs]
    paths = [item[2] for item in inputs]
    probe = CudaCollisionProbe({
        "robots": [{"links": item[0]} for item in inputs],
        "obstacles": [],
        "excluded_pairs": [pair for links, *_ in inputs
                           for pair in combinations((link["id"] for link in links), 2)],
    })

    stream = cp.cuda.get_current_stream()
    translation = cp.asarray(offset)
    projections = {mode: cp.asarray(np.asarray(builders[1].directions) @ offset)[:, None]
                   for mode, builders in sweep.items()}
    stream.synchronize()

    def run(mode):
        before = perf_counter()
        if mode == "mesh":
            parts = [builder.compute(path, tolerance=TOLERANCE)
                     for builder, path in zip(mesh, paths, strict=True)]
            # Translating a finished sweep keeps its angular error bound unchanged.
            parts[1] = replace(parts[1], links={
                name: replace(link, vertices=link.vertices+translation)
                for name, link in parts[1].links.items()
            })
            stream.synchronize()
            geometry_done = perf_counter()
            grids = [builder.voxelize(part, **GRID)
                     for builder, part in zip(mesh, parts, strict=True)]
        else:
            parts = [builder.compute(path) for builder, path in zip(sweep[mode], paths, strict=True)]
            parts[1] += projections[mode]
        stream.synchronize()
        generated = perf_counter()
        if mode != "mesh":
            geometry_done = generated
        if mode == "mesh":
            setup = generated
            if not grids[0].may_intersect(grids[1]):
                verdict = "clear"
            else:
                verdict = "hit" if scene_witness(inputs, probe, offset) else "uncertain"
        else:
            trees = tuple(bvh.build(part) for part in parts)
            stream.synchronize()
            setup = perf_counter()
            verdict = "overlap" if bvh.query(*trees).intersects else "clear"
        end = perf_counter()
        return verdict, [(generated-before)*1000, (setup-generated)*1000, (end-setup)*1000,
                         (end-generated)*1000, (geometry_done-before)*1000]

    # Warm the mesh witness even for a placement whose rasterized surfaces are disjoint.
    witness = scene_witness(inputs, probe, offset)
    modes = (*sweep, "mesh")
    reference = {mode: run(mode)[0] for mode in modes}
    if witness and (reference["mesh"] != "hit" or any(reference[m] == "clear" for m in sweep)):
        raise RuntimeError("A conservative test rejected a triangle intersection.")
    samples = {mode: [] for mode in modes}
    for i in range(rounds):
        for mode in (modes if i % 2 == 0 else modes[::-1]):
            verdict, times = run(mode)
            if verdict != reference[mode]:
                raise RuntimeError("An intersection verdict changed between runs.")
            samples[mode].append(times)

    return {
        "panda_offset_m": offset, "panda_yaw_deg": 180, "input_poses_per_robot": 5,
        "mesh_tolerance_m": TOLERANCE, "grid_pitch_m": GRID["pitch"], "rounds": rounds,
        "device": cp.cuda.runtime.getDeviceProperties(0)["name"].decode(),
        "results": {mode: {
            "verdict": reference[mode],
            **dict(zip(("generate_ms", "build_ms", "query_ms", "check_ms", "geometry_ms"),
                       map(median, zip(*samples[mode], strict=True)), strict=True)),
            "samples_ms": samples[mode],
        } for mode in modes},
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=15)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("Use a positive round count.")
    rows = []
    for offset in PLACEMENTS:
        row = measure(offset, args.rounds)
        rows.append(row)
        args.output.write_text(dumps(rows, indent=2)+"\n", encoding="utf-8")
        print(offset, {mode: {k: round(v, 3) if isinstance(v, float) else v
                              for k, v in result.items() if k != "samples_ms"}
                       for mode, result in row["results"].items()}, flush=True)


if __name__ == "__main__":
    main()
