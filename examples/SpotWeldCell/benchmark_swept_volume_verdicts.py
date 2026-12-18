"""Compare coarse robot swept bounds with error-controlled mesh classification."""

from argparse import ArgumentParser
from json import dumps
from pathlib import Path
from time import perf_counter

import cupy as cp
import numpy as np

from socs.spatial import AABB
from socs.spatial.cuda_mesh_swept_volume import CudaMeshSweptVolume
from socs.spatial.cuda_swept_bvh import CudaSweptBVH
from socs.spatial.cuda_swept_volume import CudaSweptVolume

from .benchmark_cuda_layouts import pose_batch
from .cuda_layouts import ROBOT_TITLES, make_layout


def box_intervals(centers, half, directions):
    mid = centers @ directions.T
    radius = half * np.abs(directions).sum(axis=1)
    return np.stack((mid-radius, mid+radius), axis=-1)


def overlaps(any_part, probes):
    return np.any(np.all((probes[:, None, :, 0] <= any_part[None, :, :, 1]) &
                         (any_part[None, :, :, 0] <= probes[:, None, :, 1]), axis=-1), axis=-1)


def select_boxes(aabb, dop, near, initial, half, dirs, count):
    rng = np.random.default_rng(391)
    lo = aabb[:, :, 0].min(axis=0)
    hi = aabb[:, :, 1].max(axis=0)
    random = rng.uniform(lo - 0.08, hi + 0.08, size=(24000, 3))
    centers = np.concatenate((near, random))
    projections = box_intervals(centers, half, dirs)
    starts_clear = ~overlaps(initial, projections[:, :3])
    aabb_possible = overlaps(aabb, projections[:, :3])
    dop_possible = overlaps(dop, projections)
    chosen = []
    for label, mask in (("near_mesh", np.arange(len(centers)) < len(near)),
                        ("both_filters", aabb_possible & dop_possible),
                        ("only_aabb_filter", aabb_possible & ~dop_possible),
                        ("outside_both", ~aabb_possible)):
        eligible = np.flatnonzero(mask & starts_clear)
        unused = np.setdiff1d(eligible, [i for _, i in chosen])
        for i in rng.choice(unused, min(count, len(unused)), replace=False):
            chosen.append((label, int(i)))
    return [(label, centers[i], projections[i]) for label, i in chosen]


def measure(robot, tolerance, count):
    scene, model, display, witnesses = make_layout(robot, 1)
    path = pose_batch(model, display, witnesses, 1)
    meshes = {item["id"]: np.asarray(item["triangles"]) for item in scene["robots"][0]["links"]}
    boxes = {}
    for name, mesh in meshes.items():
        vertices = mesh.reshape(-1, 3)
        boxes[name] = AABB(vertices.min(axis=0), vertices.max(axis=0))

    coarse_a = CudaSweptVolume(model, boxes)
    coarse_d = CudaSweptVolume(model, boxes, bounds="26-dop")
    bounds_a, bounds_d = coarse_a.compute(path), coarse_d.compute(path)
    bvh = CudaSweptBVH()
    left_a, left_d = bvh.build(bounds_a), bvh.build(bounds_d)
    sweeper = CudaMeshSweptVolume(model, meshes)
    sweep = sweeper.compute(path, tolerance=tolerance)

    initial = []
    near = []
    for link in sweep.links.values():
        vertices = link.vertices[0].get()
        initial.append(np.stack((vertices.min(axis=0), vertices.max(axis=0)), axis=-1))
        near.extend(link.vertices[1::7, ::max(1, link.vertices.shape[1]//100)].get().reshape(-1, 3))
    half = 0.02
    selected = select_boxes(bounds_a.get().reshape(-1, 3, 2), bounds_d.get().reshape(-1, 13, 2),
                            np.asarray(near), np.asarray(initial), half, np.asarray(coarse_d.directions), count)

    def query_coarse(tree, intervals):
        obstacle = bvh.build(cp.asarray(intervals[None, None, :, :]))
        cp.cuda.get_current_stream().synchronize()
        before = perf_counter()
        result = bvh.query(tree, obstacle)
        return result.intersects, (perf_counter()-before)*1000

    # Warm first use of the CUDA kernels and the DOP plane table.
    _, center, projections = selected[0]
    sweeper.classify_box(sweep, AABB(center-half, center+half))
    query_coarse(left_a, projections[:3])
    query_coarse(left_d, projections)
    rows = []
    for stratum, center, projections in selected:
        aabb, aabb_ms = query_coarse(left_a, projections[:3])
        dop, dop_ms = query_coarse(left_d, projections)
        before = perf_counter()
        reference = sweeper.classify_box(sweep, AABB(center-half, center+half))
        mesh_ms = (perf_counter()-before)*1000
        if (reference == "hit" and (not aabb or not dop)) or (dop and not aabb):
            raise RuntimeError("A conservative bound missed a confirmed hit.")
        rows.append(dict(stratum=stratum, center_m=center.tolist(), aabb=aabb, dop=dop, mesh=reference,
                         aabb_ms=aabb_ms, dop_ms=dop_ms, mesh_ms=mesh_ms))
    return dict(robot=ROBOT_TITLES[robot], tolerance_m=tolerance, probe_side_m=2*half, trials=rows)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--per-group", type=int, default=6)
    parser.add_argument("--tolerance", type=float, default=0.005)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.per_group < 1:
        parser.error("Use a positive count.")
    results = [measure(name, args.tolerance, args.per_group) for name in ROBOT_TITLES]
    args.output.write_text(dumps(results, indent=2)+"\n", encoding="utf-8")
    for result in results:
        print(result["robot"], len(result["trials"]), {
            verdict: sum(row["mesh"] == verdict for row in result["trials"])
            for verdict in ("clear", "uncertain", "hit")
        }, {mode: sum(row[mode] and row["mesh"] == "clear" for row in result["trials"])
            for mode in ("aabb", "dop")})


if __name__ == "__main__":
    main()
