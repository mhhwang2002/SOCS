"""Compare direct CUDA BVH traversal and Warp on the same ABB batch."""

from argparse import ArgumentParser
from json import dumps
from pathlib import Path
from statistics import median
from time import perf_counter

import numpy as np

from socs.spatial.polyhedral_sweep import DIRECTIONS

from ._mesh_bvh import build_trees
from ._scene import scene_pairs
from .benchmark_mesh import abb_input


def inputs(scene, poses):
    links, obstacles, pairs = scene_pairs(scene)
    items = [*links, *obstacles]
    indices = {item["id"]: i for i, item in enumerate(items)}
    meshes = [np.asarray(item["triangles"], dtype=np.float32).reshape(-1, 3) for item in items]
    source, target = np.array([sorted((indices[a], indices[b]), key=lambda i: len(meshes[i]))
                               for a, b in pairs]).T
    offsets = np.cumsum([0, *map(len, meshes)])
    tasks = [(pair, vertex) for pair, i in enumerate(source)
             for vertex in range(offsets[i], offsets[i + 1], 3)]

    def transforms():
        rotations = np.tile(np.eye(3), (len(poses), len(items), 1, 1))
        origins = np.zeros((len(poses), len(items), 3))
        for item in obstacles:
            if "transform" in item:
                frame = item["transform"]
                rotations[:, indices[item["id"]]] = np.asarray(frame["basis"]).T
                origins[:, indices[item["id"]]] = frame["origin"]
        for row, pose in enumerate(poses):
            for name, frame in pose.items():
                rotations[row, indices[name]] = np.asarray(frame["basis"]).T
                origins[row, indices[name]] = frame["origin"]
        inverse = rotations[:, target].swapaxes(-1, -2)
        delta = origins[:, source] - origins[:, target]
        return inverse @ rotations[:, source], (inverse @ delta[..., None])[..., 0]

    return pairs, meshes, target, offsets, tasks, transforms


def direct(scene, poses, rounds):
    import cupy as cp

    pairs, meshes, target, offsets, tasks, transforms = inputs(scene, poses)
    directions = np.asarray(DIRECTIONS, dtype=np.float32)
    radii, slabs = [], []

    def collect(points, low, high):
        center = (low + high) / 2
        radii.append(np.linalg.norm(points - center, axis=1).max() + 2e-7)
        projected = points @ directions.T
        slabs.append(np.stack((projected.min(axis=0) - 2e-7, projected.max(axis=0) + 2e-7), axis=-1))

    nodes, roots, aabb, obb = build_trees({i: meshes[i] for i in sorted(set(target))}, offsets,
                                         collect_bounds=collect)
    source = Path(__file__).with_name("_mesh_bvh.cu").read_text(encoding="utf-8")
    prefix = (cp.asarray(np.concatenate(meshes)), cp.asarray(tasks, dtype=np.int32),
              cp.asarray([roots[i] for i in target], dtype=np.int32), cp.asarray(nodes, dtype=np.int32))
    extra = tuple(cp.asarray(values, dtype=np.float32) for values in (radii, directions, slabs))
    grid = ((len(poses) * len(tasks) + 255) // 256,)
    dimensions = tuple(map(np.int32, (len(poses), len(tasks), len(pairs))))
    shape = (len(poses), len(pairs))
    rows, all_hits = [], {}
    for kind, name in enumerate(("AABB", "OBB", "Sphere", "26-DOP")):
        kernel = cp.RawKernel(source, "collide", options=("--fmad=false", f"-DSOCS_BOUND_KIND={kind}"))
        kernel.compile()
        boxes = obb if kind == 1 else aabb
        geometry = tuple(cp.asarray([b[i] for b in boxes], dtype=np.float32) for i in (0, 1))
        axes = cp.asarray([b[2].T for b in obb], dtype=np.float32) if kind == 1 else cp.empty(0, np.float32)

        def run(geometry_transforms, hits, stats=np.uint64(0)):
            kernel(grid, (256,), (*prefix, *geometry, axes, *extra, *geometry_transforms, *dimensions,
                                  hits, stats))

        def prepare():
            return tuple(cp.asarray(values, dtype=np.float32) for values in transforms())

        def check(geometry_transforms):
            hits = cp.zeros(shape, dtype=np.int32)
            run(geometry_transforms, hits)
            return [[list(pairs[i]) for i in np.flatnonzero(row)] for row in hits.get()]

        expected = check(prepare())
        timing = measure_phases(prepare, check, cp.cuda.get_current_stream().synchronize, expected, rounds)
        geometry_transforms = prepare()
        hits = cp.empty(shape, dtype=np.int32)
        kernel_times = []
        for _ in range(rounds):
            hits.fill(0)
            start, end = cp.cuda.Event(), cp.cuda.Event()
            start.record()
            run(geometry_transforms, hits)
            end.record()
            end.synchronize()
            kernel_times.append(cp.cuda.get_elapsed_time(start, end))
        stats = cp.empty((len(poses) * len(tasks), 2), dtype=np.int32)
        hits.fill(0)
        run(geometry_transforms, hits, stats)
        visits, tests = stats.get().sum(axis=0, dtype=np.int64)
        rows.append({"engine": "Direct CUDA", "bounds": name, "nodeVisits": int(visits),
                     "triangleTests": int(tests), **timing, "medianKernelMs": median(kernel_times),
                     "kernelSamplesMs": kernel_times})
        all_hits[name] = expected
    return rows, all_hits


def measure_phases(prepare, check, synchronize, expected, rounds):
    preparation, collision, total = [], [], []
    for _ in range(rounds):
        start = perf_counter()
        transforms = prepare()
        synchronize()
        ready = perf_counter()
        result = check(transforms)
        end = perf_counter()
        assert result == expected
        preparation.append((ready - start) * 1000)
        collision.append((end - ready) * 1000)
        total.append((end - start) * 1000)
    return {"medianUpdateMs": median(preparation), "medianCollisionMs": median(collision),
            "medianMs": median(total), "samplesMs": total, "updateSamplesMs": preparation,
            "collisionSamplesMs": collision}


def warp_reference(scene, poses, rounds):
    import warp as wp
    from .warp_probe import WarpCollisionProbe

    wp.config.log_level = wp.LOG_ERROR
    probe = WarpCollisionProbe(scene)
    expected = [[list(pair) for pair in hits] for hits in probe.check_transform_batch(poses)]

    def check(transforms):
        buffers = probe._buffers(len(poses))
        probe._launch(transforms, buffers)
        return [[list(probe._pairs[i]) for i in np.flatnonzero(row)] for row in buffers.numpy()]

    timing = measure_phases(lambda: probe._prepare(poses), check,
                            lambda: wp.synchronize_device(probe.device), expected, rounds)
    kernel_times = []
    transforms = probe._prepare(poses)
    buffers = probe._buffers(len(poses))
    for _ in range(rounds):
        wp.synchronize_device(probe.device)
        wp.timing_begin(wp.TIMING_KERNEL)
        probe._launch(transforms, buffers)
        activity = wp.timing_end()
        kernel_times.append(sum(event.elapsed for event in activity if "intersect_mesh_pairs" in event.name))
    if not all(kernel_times):
        raise RuntimeError("Warp timing did not capture collision kernel activity.")
    return {"engine": "Warp built-in", "bounds": "AABB", **timing,
            "medianKernelMs": median(kernel_times), "kernelSamplesMs": kernel_times,
            "device": probe.device.name}, expected


def warp_matched(scene, poses, expected, rounds):
    import warp as wp
    from .benchmark_obb_bvh import traverse

    pairs, meshes, target, offsets, tasks, relative = inputs(scene, poses)
    nodes, roots, aabb, obb = build_trees({i: meshes[i] for i in sorted(set(target))}, offsets)
    device = wp.get_device("cuda:0")
    common = (wp.array(np.concatenate(meshes), dtype=wp.vec3, device=device),
              wp.array(tasks, dtype=wp.vec2i, device=device),
              wp.array([roots[i] for i in target], dtype=wp.int32, device=device),
              wp.array(nodes, dtype=wp.vec2i, device=device))
    dims = (len(poses), len(tasks))

    def prepare():
        rotation, translation = relative()
        return wp.array(rotation, dtype=wp.mat33, device=device), wp.array(translation, dtype=wp.vec3, device=device)

    for name, bounds in (("AABB", aabb), ("OBB", obb)):
        oriented = name == "OBB"
        geometry = (wp.array([b[0] for b in bounds], dtype=wp.vec3, device=device),
                    wp.array([b[1] for b in bounds], dtype=wp.vec3, device=device),
                    wp.array([b[2] for b in bounds] if oriented else np.empty((0, 3, 3)),
                             dtype=wp.mat33, device=device))
        no_counts = wp.empty((0, 0), dtype=wp.vec2i, device=device)

        def launch(transforms, output, counts):
            wp.launch(traverse, dims, inputs=[*common, *geometry, oriented, *transforms, output, counts],
                      block_dim=256, device=device)

        def check(transforms):
            output = wp.zeros((len(poses), len(pairs)), dtype=wp.int32, device=device)
            launch(transforms, output, no_counts)
            return [[list(pairs[i]) for i in np.flatnonzero(row)] for row in output.numpy()]

        assert check(prepare()) == expected
        timing = measure_phases(prepare, check, lambda: wp.synchronize_device(device), expected, rounds)
        transforms = prepare()
        output = wp.zeros((len(poses), len(pairs)), dtype=wp.int32, device=device)
        kernel_times = []
        for _ in range(rounds):
            output.zero_()
            wp.synchronize_device(device)
            wp.timing_begin(wp.TIMING_KERNEL)
            launch(transforms, output, no_counts)
            activity = wp.timing_end()
            kernel_times.append(sum(event.elapsed for event in activity if "traverse" in event.name))
        assert all(kernel_times)
        counts = wp.empty(dims, dtype=wp.vec2i, device=device)
        launch(transforms, output, counts)
        visits, tests = counts.numpy().sum(axis=(0, 1), dtype=np.int64)
        yield {"engine": "Warp custom", "bounds": name, "nodeVisits": int(visits), "triangleTests": int(tests),
               **timing, "medianKernelMs": median(kernel_times), "kernelSamplesMs": kernel_times}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("direct", "warp", "both"), default="both")
    parser.add_argument("--rounds", type=int, default=7)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    scene, poses = abb_input(True)
    report = {"scene": scene["id"], "poses": len(poses), "rounds": args.rounds}
    rows, verdicts = [], {}
    if args.backend != "warp":
        rows, verdicts = direct(scene, poses, args.rounds)
    if args.backend != "direct":
        row, expected = warp_reference(scene, poses, args.rounds)
        rows.insert(0, row)
        rows[1:1] = list(warp_matched(scene, poses, expected, args.rounds))
        verdicts["Warp"] = expected
    reference = verdicts.get("Warp", verdicts.get("AABB"))
    for name, hits in verdicts.items():
        if hits != reference:
            mismatch = next(i for i, (a, b) in enumerate(zip(hits, reference, strict=True)) if a != b)
            raise RuntimeError(f"{name} disagrees at pose {mismatch}: {hits[mismatch]} vs {reference[mismatch]}")
    result = dumps({**report, "collisionPoses": sum(map(bool, reference)), "results": rows}, indent=2)
    if args.output:
        args.output.write_text(result + "\n", encoding="utf-8")
    print(result)


if __name__ == "__main__":
    main()
