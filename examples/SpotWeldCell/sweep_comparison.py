"""Compare exact translating ABB link-box sweeps with SOCS 26-DOP bounds."""

from argparse import ArgumentParser
from csv import DictWriter
from itertools import combinations, product
from math import hypot
from pathlib import Path
from random import Random
from statistics import median
from time import perf_counter_ns

from socs.collision_probe.benchmark_mesh import abb_input
from socs.spatial import OBB
from socs.spatial.polyhedral_sweep import (
    SweptPart, box_intervals, dot, enclose_endpoints, sweeps_may_intersect,
)


def add(a, b):
    return tuple(x + y for x, y in zip(a, b, strict=True))


def scale(a, factor):
    return tuple(factor * x for x in a)


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y * w - z * v, z * u - x * w, x * v - y * u


def unit_axes(pairs):
    axes = []
    for a, b in pairs:
        axis = cross(a, b)
        length = hypot(*axis)
        if length > 1e-12:
            axes.append(scale(axis, 1 / length))
    return axes


def polyhedral_sweep(box, travel):
    """Return vertices, edge directions and face normals of the swept box."""
    generators = tuple(scale(axis, size) for axis, size in zip(box.axes, box.half_sizes, strict=True))
    start_vertices = []
    for signs in product((-1, 1), repeat=3):
        vertex = box.center
        for generator, sign in zip(generators, signs, strict=True):
            vertex = add(vertex, scale(generator, sign))
        start_vertices.append(vertex)
    vertices = (*start_vertices, *(add(p, travel) for p in start_vertices))
    # The swept box is a Minkowski sum with a line segment. Its edge
    # directions are the generators, and face normals are their cross products.
    edges = (*box.axes, scale(travel, 1 / hypot(*travel)))
    return vertices, edges, unit_axes(combinations(edges, 2))


def polyhedra_intersect(first, second):
    first_points, first_edges, first_normals = first
    second_points, second_edges, second_normals = second
    for axis in (*first_normals, *second_normals, *unit_axes(product(first_edges, second_edges))):
        a = [dot(point, axis) for point in first_points]
        b = [dot(point, axis) for point in second_points]
        if max(a) < min(b) - 1e-10 or max(b) < min(a) - 1e-10:
            return False
    return True


def polyhedral_hits(first, second):
    return any(polyhedra_intersect(a, b) for a in first for b in second)


def dop_sweep(box, travel):
    end = OBB(add(box.center, travel), box.axes, box.half_sizes)
    intervals = enclose_endpoints(box_intervals(box), box_intervals(end), 0.)
    return SweptPart(intervals, box, end, 0.)


def robot_boxes(links, pose, offset):
    boxes = []
    for link in links:
        frame = pose[link["id"]]
        axes = tuple(map(tuple, frame["basis"]))
        center = add(frame["origin"], offset)
        for axis, value in zip(axes, link["box"]["center"], strict=True):
            center = add(center, scale(axis, value))
        boxes.append(OBB(center, axes, link["box"]["half"]))
    return boxes


def measure(build, intersects, first, second, travel_a, travel_b, rounds):
    build_times, check_times = [], []
    for _ in range(rounds):
        start = perf_counter_ns()
        swept_a = [build(box, travel_a) for box in first]
        swept_b = [build(box, travel_b) for box in second]
        built = perf_counter_ns()
        hit = intersects(swept_a, swept_b)
        checked = perf_counter_ns()
        build_times.append((built - start) / 1000)
        check_times.append((checked - built) / 1000)
    return round(median(build_times), 3), round(median(check_times), 3), hit


def run(rounds):
    scene, _, model, angles = abb_input(with_kinematics=True)
    links = scene["robots"][0]["links"]
    poses = model.transforms(angles, [link["id"] for link in links])
    rng = Random(17)
    methods = ((polyhedral_sweep, polyhedral_hits), (dop_sweep, sweeps_may_intersect))
    for index, pose in enumerate(poses):
        for offset_x in (0.15, 0.40, 1.60):
            other_index = (index * 7 + 5) % len(poses)
            offset = (offset_x, rng.uniform(-.25, .25), rng.uniform(-.12, .12))
            first = robot_boxes(links, pose, (0., 0., 0.))
            second = robot_boxes(links, poses[other_index], offset)
            travel_a = tuple(rng.uniform(-.45, .45) for _ in range(3))
            travel_b = tuple(rng.uniform(-.45, .45) for _ in range(3))
            order = (0, 1) if index % 2 == 0 else (1, 0)
            results = {}
            for method in order:
                results[method] = measure(*methods[method], first, second, travel_a, travel_b, rounds)
            (poly_build, poly_check, poly_hit), (dop_build, dop_check, dop_hit) = results[0], results[1]
            if poly_hit and not dop_hit:
                raise RuntimeError(f"26-DOP rejected an intersecting sweep at pose {index}, offset {offset}")
            row = {"pose_a": index, "pose_b": other_index, "offset_band_m": offset_x,
                   "repeats": rounds, "poly_build_us": poly_build, "poly_check_us": poly_check,
                   "poly_hit": poly_hit, "dop_build_us": dop_build, "dop_check_us": dop_check,
                   "dop_may_hit": dop_hit}
            for name, vector in (("offset_b", offset), ("travel_a", travel_a), ("travel_b", travel_b)):
                row.update({f"{name}_{axis}_m": value for axis, value in zip("xyz", vector, strict=True)})
            yield row


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=7)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    rows = list(run(args.rounds))
    with args.output.open("w", encoding="utf-8", newline="") as output:
        writer = DictWriter(output, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
