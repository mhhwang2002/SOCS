"""Compare target mesh AABB and OBB trees on identical ABB triangle queries."""

from argparse import ArgumentParser
import json
from pathlib import Path
from statistics import median
from time import perf_counter

import numpy as np
import warp as wp
from warp.geometry import intersect_tri_tri

from ._mesh_bvh import build_trees
from .benchmark_mesh import abb_input
from .warp_probe import WarpCollisionProbe


@wp.func
def overlaps(center: wp.vec3, half: wp.vec3, offset: wp.vec3, size: wp.vec3, basis: wp.mat33):
    # SAT for the query AABB and target OBB. The basis stores OBB axes in columns.
    delta = offset - center
    for i in range(3):
        world = wp.vec3()
        world[i] = 1.0
        local = wp.vec3(basis[0, i], basis[1, i], basis[2, i])
        if separating(world, delta, half, size, basis) or separating(local, delta, half, size, basis):
            return False
        for j in range(3):
            other = wp.vec3()
            other[j] = 1.0
            if separating(wp.cross(local, other), delta, half, size, basis):
                return False
    return True


@wp.func
def separating(axis: wp.vec3, delta: wp.vec3, half: wp.vec3, size: wp.vec3, basis: wp.mat33):
    radius = wp.dot(wp.abs(axis), half) + wp.dot(wp.abs(wp.transpose(basis) @ axis), size)
    return wp.abs(wp.dot(axis, delta)) > radius + 1.0e-7


@wp.func
def triangle_hit(a: wp.vec3, b: wp.vec3, c: wp.vec3, vertices: wp.array[wp.vec3], i: int):
    return intersect_tri_tri(a, b, c, vertices[i], vertices[i + 1], vertices[i + 2], tol=1.0e-12)


@wp.kernel(enable_backward=False)
def traverse(
    vertices: wp.array[wp.vec3], tasks: wp.array[wp.vec2i], roots: wp.array[int],
    nodes: wp.array[wp.vec2i], centers: wp.array[wp.vec3], sizes: wp.array[wp.vec3],
    bases: wp.array[wp.mat33], oriented: bool,
    rotations: wp.array2d[wp.mat33], translations: wp.array2d[wp.vec3],
    hits: wp.array2d[int], counts: wp.array2d[wp.vec2i],
):
    pose, task_id = wp.tid()
    task = tasks[task_id]
    pair, vertex = task[0], task[1]
    rotation, translation = rotations[pose, pair], translations[pose, pair]
    a = rotation @ vertices[vertex] + translation
    b = rotation @ vertices[vertex + 1] + translation
    c = rotation @ vertices[vertex + 2] + translation
    low = wp.min(a, wp.min(b, c)) - wp.vec3(1.0e-7)
    high = wp.max(a, wp.max(b, c)) + wp.vec3(1.0e-7)
    center = (low + high) * 0.5
    half = (high - low) * 0.5
    node = roots[pair]
    end = nodes[node][0]
    visits, checks = int(0), int(0)
    while node < end:
        visits += 1
        info = nodes[node]
        if oriented:
            hit = overlaps(center, half, centers[node], sizes[node], bases[node])
        else:
            delta = wp.abs(center - centers[node])
            total = half + sizes[node]
            hit = delta[0] <= total[0] and delta[1] <= total[1] and delta[2] <= total[2]
        if not hit:
            node = info[0]
            continue
        if info[1] >= 0:
            checks += 1
            if triangle_hit(a, b, c, vertices, info[1]):
                wp.atomic_max(hits, pose, pair, 1)
                break
        node += 1
    if counts.shape[0] > 0:
        counts[pose, task_id] = wp.vec2i(visits, checks)


@wp.kernel(enable_backward=False)
def count_native(
    vertices: wp.array[wp.vec3], tasks: wp.array[wp.vec2i], meshes: wp.array[wp.uint64],
    offsets: wp.array[int], rotations: wp.array2d[wp.mat33], translations: wp.array2d[wp.vec3],
    hits: wp.array2d[int], counts: wp.array2d[int],
):
    pose, task_id = wp.tid()
    task = tasks[task_id]
    pair, vertex = task[0], task[1]
    rotation, translation = rotations[pose, pair], translations[pose, pair]
    a = rotation @ vertices[vertex] + translation
    b = rotation @ vertices[vertex + 1] + translation
    c = rotation @ vertices[vertex + 2] + translation
    low = wp.min(a, wp.min(b, c)) - wp.vec3(1.0e-7)
    high = wp.max(a, wp.max(b, c)) + wp.vec3(1.0e-7)
    query = wp.mesh_query_aabb(meshes[pair], low, high)
    face, checks = int(0), int(0)
    while wp.mesh_query_next(query, face):
        checks += 1
        if triangle_hit(a, b, c, vertices, offsets[pair] + 3 * face):
            wp.atomic_max(hits, pose, pair, 1)
            break
    counts[pose, task_id] = checks


@wp.func_native("""
    auto mesh = wp::mesh_get(mesh_id);
    auto query = wp::mesh_query_aabb(mesh_id, low, high);
    int visits = 0, checks = 0;
    while (query.count) {
        int node = query.stack[--query.count];
        ++visits;
        auto lo = wp::bvh_load_node(mesh.bvh.node_lowers, node);
        auto hi = wp::bvh_load_node(mesh.bvh.node_uppers, node);
        if (!wp::AabbNodeTest{}(query, reinterpret_cast<wp::vec3&>(lo),
                               reinterpret_cast<wp::vec3&>(hi)))
            continue;
        if (!lo.b) {
            query.stack[query.count++] = lo.i;
            query.stack[query.count++] = hi.i;
            continue;
        }
        for (int slot = lo.i; slot < hi.i; ++slot) {
            int face = wp::bvh_load_int(mesh.bvh.primitive_indices, slot);
            if (hi.i - lo.i != 1 && !wp::AabbPrimitiveTest{}(query, mesh, face))
                continue;
            ++checks;
            if (checks == limit)
                return wp::vec_t<2, int>(visits, checks);
        }
    }
    return wp::vec_t<2, int>(visits, checks);
""")
def trace_native(mesh_id: wp.uint64, low: wp.vec3, high: wp.vec3, limit: int) -> wp.vec2i: ...


@wp.kernel(enable_backward=False)
def count_native_nodes(
    vertices: wp.array[wp.vec3], tasks: wp.array[wp.vec2i], meshes: wp.array[wp.uint64],
    offsets: wp.array[int], rotations: wp.array2d[wp.mat33], translations: wp.array2d[wp.vec3],
    counts: wp.array2d[wp.vec2i],
):
    pose, task_id = wp.tid()
    pair, vertex = tasks[task_id][0], tasks[task_id][1]
    rotation, translation = rotations[pose, pair], translations[pose, pair]
    a = rotation @ vertices[vertex] + translation
    b = rotation @ vertices[vertex + 1] + translation
    c = rotation @ vertices[vertex + 2] + translation
    low = wp.min(a, wp.min(b, c)) - wp.vec3(1.0e-7)
    high = wp.max(a, wp.max(b, c)) + wp.vec3(1.0e-7)
    query = wp.mesh_query_aabb(meshes[pair], low, high)
    face, tests, limit = int(0), int(0), int(-1)
    while wp.mesh_query_next(query, face):
        tests += 1
        if triangle_hit(a, b, c, vertices, offsets[pair] + 3 * face):
            limit = tests
            break
    counts[pose, task_id] = trace_native(meshes[pair], low, high, limit)


def prepare_relative(probe, poses, device):
    rotations = np.repeat(probe._rotations[None], len(poses), axis=0)
    origins = np.repeat(probe._origins[None], len(poses), axis=0)
    for row, pose in enumerate(poses):
        for identifier, frame in pose.items():
            i = probe._indices[identifier]
            rotations[row, i] = np.asarray(frame["basis"]).T
            origins[row, i] = frame["origin"]
    sources, targets = probe._pair_items.T
    inverse = rotations[:, targets].swapaxes(-1, -2)
    delta = origins[:, sources] - origins[:, targets]
    return (wp.array(inverse @ rotations[:, sources], dtype=wp.mat33, device=device),
            wp.array((inverse @ delta[..., None])[..., 0], dtype=wp.vec3, device=device))


def timed(check, expected, rounds):
    if check() != expected:
        raise RuntimeError("Collision pairs disagree with Warp's built-in probe.")
    samples = []
    for _ in range(rounds):
        start = perf_counter()
        result = check()
        samples.append(1000 * (perf_counter() - start))
        if result != expected:
            raise RuntimeError("Collision pairs disagree with Warp's built-in probe.")
    return {"medianMs": median(samples), "samplesMs": samples}


def measure(rounds):
    scene, poses = abb_input(True)
    probe = WarpCollisionProbe(scene)
    native = probe.check_transform_batch(poses)
    expected = np.array([[pair in hits for pair in probe._pairs] for hits in native], dtype=np.int32)
    shape = expected.shape

    def native_check():
        return probe.check_transform_batch(poses)

    results = [{"tree": "Warp built-in AABB", "device": probe.device.name,
                "nodeVisits": None, **timed(native_check, native, rounds)}]
    dimensions = (len(poses), len(probe._mesh_inputs[1]))
    hits = wp.zeros(shape, dtype=wp.int32, device=probe.device)
    native_counts = wp.empty(dimensions, dtype=wp.int32, device=probe.device)
    wp.launch(count_native, dimensions, inputs=[*probe._mesh_inputs, *probe._prepare(poses), hits, native_counts],
              block_dim=probe.collision_block_dim, device=probe.device)
    np.testing.assert_array_equal(hits.numpy(), expected)
    native_tests = native_counts.numpy()
    results[0]["triangleTests"] = int(native_tests.sum(dtype=np.int64))
    # The public iterator does not expose internal-node visits. Mirror the
    # installed Warp traversal and verify its triangle count for every task.
    if wp.__version__ == "1.20.1":
        counts = wp.empty(dimensions, dtype=wp.vec2i, device=probe.device)
        wp.launch(count_native_nodes, dimensions, inputs=[*probe._mesh_inputs, *probe._prepare(poses), counts],
                  block_dim=probe.collision_block_dim, device=probe.device)
        trace = counts.numpy()
        np.testing.assert_array_equal(trace[:, :, 1], native_tests)
        results[0]["nodeVisits"] = int(trace[:, :, 0].sum(dtype=np.int64))

    offsets = np.cumsum([0] + [len(points) for points in probe._triangles])
    vertices = np.concatenate(probe._triangles)
    tasks = probe._mesh_inputs[1].numpy()
    targets = probe._pair_items[:, 1]
    nodes, roots, aabb, obb = build_trees({i: probe._triangles[i] for i in sorted(set(targets))}, offsets)
    for device in ("cpu", probe.device):
        common = (
            wp.array(vertices, dtype=wp.vec3, device=device),
            wp.array(tasks, dtype=wp.vec2i, device=device),
            wp.array([roots[i] for i in targets], dtype=wp.int32, device=device),
            wp.array(nodes, dtype=wp.vec2i, device=device),
        )
        no_counts = wp.empty((0, 0), dtype=wp.vec2i, device=device)
        for label, bounds in (("Matched AABB", aabb), ("Matched OBB", obb)):
            oriented = label == "Matched OBB"
            geometry = (
                wp.array([b[0] for b in bounds], dtype=wp.vec3, device=device),
                wp.array([b[1] for b in bounds], dtype=wp.vec3, device=device),
                wp.array([b[2] for b in bounds] if oriented else np.empty((0, 3, 3)),
                         dtype=wp.mat33, device=device),
            )

            def check(counts=no_counts):
                transforms = prepare_relative(probe, poses, device)
                output = wp.zeros(shape, dtype=wp.int32, device=device)
                wp.launch(traverse, dimensions, inputs=[*common, *geometry, oriented, *transforms, output, counts],
                          block_dim=probe.collision_block_dim, device=device)
                return output.numpy()

            def check_pairs():
                return [[probe._pairs[i] for i in np.flatnonzero(row)] for row in check()]

            timing = timed(check_pairs, native, rounds)
            counts = wp.empty(dimensions, dtype=wp.vec2i, device=device)
            np.testing.assert_array_equal(check(counts), expected)
            visits, tests = counts.numpy().sum(axis=(0, 1), dtype=np.int64)
            results.append({"tree": label, "device": str(device), "nodeVisits": int(visits),
                            "triangleTests": int(tests), **timing})
    return {"scene": scene["id"], "poses": len(poses), "pairsPerPose": len(probe._pairs),
            "queriesPerPose": dimensions[1], "collisionPoses": sum(map(bool, native)),
            "device": probe.device.name, "warp": wp.__version__, "rounds": rounds, "results": results}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=5)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    wp.config.log_level = wp.LOG_ERROR
    output = json.dumps(measure(args.rounds), indent=2)
    if args.output:
        args.output.write_text(output + "\n", encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()
