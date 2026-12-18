"""Four two-ABB layouts classified by nominal swept-volume endpoint interference."""

from argparse import ArgumentParser
from dataclasses import dataclass
from itertools import pairwise
from json import dumps
from math import ceil, radians
from pathlib import Path

import numpy as np

from socs.collision_probe.kinematics import KinematicModel
from socs.spatial import AABB

from .cuda_layouts import _mount, _template


@dataclass(frozen=True)
class Layout:
    name: str
    spacing_m: float
    first_joint_degrees: tuple
    bits: tuple


LAYOUTS = (
    Layout("interior_crossing", .80, ((60, -50), (60, -70)), (0, 0, 0, 0)),
    Layout("start_interference", .70, ((30, 130), (-70, 60)), (1, 0, 0, 0)),
    Layout("goal_interference", .70, ((-120, -10), (-40, 80)), (0, 1, 0, 0)),
    Layout("mutual_goal_detour", .70, ((80, -20), (80, -20)), (0, 1, 0, 1)),
)


def make_layout(layout):
    """Return the scene, compound model, endpoint vectors, and per-arm sweep inputs."""
    links, frames, neutral, _ = _template("abb")
    mounted = [_mount(links, frames, name, (side*layout.spacing_m/2, 0., 0.), yaw)
               for name, side, yaw in (("A", -1, 0.), ("B", 1, np.pi))]
    scene = {"id": layout.name, "robots": [{"links": ls} for ls, _, _ in mounted], "obstacles": []}
    model = KinematicModel(frame for _, frames, _ in mounted for frame in frames)
    endpoints = [tuple((radians(a), *neutral[1:])) for limits in layout.first_joint_degrees for a in limits]
    pair = [(endpoints[i], endpoints[i+1]) for i in (0, 2)]
    start, goal = tuple(q for p in pair for q in p[0]), tuple(q for p in pair for q in p[1])
    sweep_inputs = []
    for ls, fs, _ in mounted:
        boxes = {}
        for link in ls:
            points = np.asarray(link["triangles"]).reshape(-1, 3)
            boxes[link["id"]] = AABB(points.min(axis=0), points.max(axis=0))
        sweep_inputs.append((KinematicModel(fs), boxes))
    return scene, model, start, goal, sweep_inputs


def sample_edge(start, goal, spacing):
    segments = max(1, ceil(max(abs(a - b) for a, b in zip(start, goal, strict=True)) / spacing))
    return np.linspace(start, goal, segments+1)


def folded_detour(start, goal):
    n = len(start) // 2
    folded = tuple(map(radians, (0, -35, 0, 60, 0)))
    return (
        start, (*start[:n], start[n], *folded), (*start[:n], goal[n], *folded),
        (*goal[:n], goal[n], *folded), goal,
    )


def validate(layout):
    from socs.collision_probe import CudaCollisionProbe
    from socs.spatial.cuda_swept_bvh import CudaSweptBVH
    from socs.spatial.cuda_swept_volume import CudaSweptVolume

    scene, model, start, goal, inputs = make_layout(layout)
    engine = CudaSweptBVH()
    sweepers = [CudaSweptVolume(arm, boxes, bounds="26-dop") for arm, boxes in inputs]
    n = len(start) // 2

    def pose_parts(q):
        return (q[:n], q[n:])

    def tree(arm, a, b):
        return engine.build(sweepers[arm].compute(sample_edge(a, b, radians(10.000001))))

    def trees(a, b):
        return [tree(i, p, q) for i, (p, q) in enumerate(zip(pose_parts(a), pose_parts(b), strict=True))]

    fixed = (trees(start, start), trees(goal, goal))
    swept = trees(start, goal)
    bits = tuple(int(engine.query(ends[i], swept[1-i]).intersects)
                 for i in range(2) for ends in fixed)
    assert bits == layout.bits and engine.query(*swept).intersects
    assert not any(engine.query(*pair).intersects for pair in fixed)

    probe = CudaCollisionProbe(scene, kinematics=model)
    direct = sample_edge(start, goal, .01)
    direct_hits = probe.check_joint_batch(direct)
    inter_robot_hits = [any(a.split(".")[0] != b.split(".")[0] for a,b in hits) for hits in direct_hits]
    assert not direct_hits[0] and not direct_hits[-1] and any(inter_robot_hits)

    # Move one arm at a time on the nominal routes, staying at each reached pose.
    serial = {}
    def valid_edge(a, b):
        return (not engine.query(*trees(a, b)).intersects
                and not any(probe.check_joint_batch(sample_edge(a, b, .01))))

    for name, mid in (("A_then_B", (*goal[:n], *start[n:])),
                      ("B_then_A", (*start[:n], *goal[n:]))):
        serial[name] = valid_edge(start, mid) and valid_edge(mid, goal)
    expected = {
        "interior_crossing": (True, True), "start_interference": (True, False),
        "goal_interference": (False, True), "mutual_goal_detour": (False, False),
    }
    assert tuple(serial.values()) == expected[layout.name]
    reference_detour = None
    if layout.name == "mutual_goal_detour":
        reference_detour = folded_detour(start, goal)
        # Subdivide the folded motion before making its conservative sweep.
        for a, b in pairwise(reference_detour):
            refined = sample_edge(a, b, .12)
            assert all(valid_edge(s, t) for s, t in pairwise(refined))
    return {"scene": layout.name, "base_spacing_m": layout.spacing_m,
            "first_joint_degrees": layout.first_joint_degrees, "endpoint_bits": bits,
            "straight_samples": len(direct), "straight_collision_samples": sum(inter_robot_hits),
            "both_endpoints_clear": True, "nominal_serial_orders": serial,
            "reference_detour": reference_detour}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    data = [validate(layout) for layout in LAYOUTS]
    output = dumps(data, indent=2)+"\n"
    if args.output:
        args.output.write_text(output, encoding="utf-8")
    print(output, end="")


if __name__ == "__main__":
    main()
