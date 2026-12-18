"""Check ABB and Panda pose batches against ground-aligned Stanford mesh obstacles."""

from argparse import ArgumentParser
from itertools import combinations
from json import dumps
from pathlib import Path
from statistics import median
from time import perf_counter

import numpy as np

from . import BVH_BOUNDS, create_collision_probe
from .benchmark_mesh import abb_input, mesh_item, panda_input, stl_triangles


ASSETS = Path(__file__).with_name("data") / "stanford_obstacles"
OBSTACLES = {"bunny": "stanford_bunny.stl", "dragon": "stanford_dragon_res3.stl"}
LAYOUTS = {"abb": (0.7, 0.0), "panda": (0.0, 0.1)}
OBSTACLE_Y = {"bunny": -0.26, "dragon": 0.26}


def make_scene(height_fraction=0.8, x=None, y=0.0, *, robot="abb"):
    if robot == "panda":
        scene, _, model, angles = panda_input(with_kinematics=True)
    else:
        scene, _, model, angles = abb_input(True, with_kinematics=True)
    default_x, z = LAYOUTS[robot]
    x = default_x if x is None else x
    links = scene["robots"][0]["links"]
    rotations, origins = model.world_frames(angles[:1])
    vertices = []
    for link in links:
        index = model.indices[link["id"]]
        points = np.asarray(link["triangles"]).reshape(-1, 3)
        vertices.append(points @ rotations[0, index].T + origins[0, index])
    robot_height = float(np.ptp(np.concatenate(vertices)[:, 2]))

    obstacles, placements = [], []
    for name, filename in OBSTACLES.items():
        points = np.asarray(stl_triangles(ASSETS / filename), dtype=float)
        points = np.ascontiguousarray(points[..., (0, 2, 1)])
        points[..., 1] *= -1
        flat = points.reshape(-1, 3)
        low, high = flat.min(axis=0), flat.max(axis=0)
        scale = robot_height * height_fraction / (high[2] - low[2])
        flat -= ((low[0] + high[0]) / 2, (low[1] + high[1]) / 2, low[2])
        flat *= scale
        center = (x, y + OBSTACLE_Y[name], z)
        flat += center
        obstacles.append(mesh_item(name, None, points.tolist()))
        placements.append({"name": name, "triangles": len(points), "scale": scale, "footprintCenterM": center})
    scene = {
        **scene, "id": f"{robot}_stanford_obstacles", "obstacles": obstacles,
        "excluded_pairs": [pair for assembly in scene["robots"]
                           for pair in combinations((link["id"] for link in assembly["links"]), 2)],
    }
    return scene, model, angles, robot_height, placements


def measure(height_fraction, x, y, rounds, *, robot="abb"):
    scene, model, angles, robot_height, placements = make_scene(height_fraction, x, y, robot=robot)
    rows = []
    baseline = None
    for bounds in BVH_BOUNDS:
        probe = create_collision_probe(scene, kinematics=model, bvh_bounds=bounds)
        hits = probe.check_joint_batch(angles)
        if baseline is None:
            baseline = hits
        if hits != baseline:
            raise RuntimeError(f"{bounds}: collision pairs differ from AABB for {robot}")
        samples = []
        for _ in range(rounds):
            start = perf_counter()
            result = probe.check_joint_batch(angles)
            samples.append((perf_counter() - start) * 1000)
            if result != hits:
                raise RuntimeError(f"{bounds}: repeated query differs for {robot}")
        rows.append({"bounds": bounds, "medianMs": median(samples), "samplesMs": samples})
    return {
        "robot": robot, "device": probe.device.name, "rounds": rounds,
        "obstacles": placements,
        "referenceRobotHeightM": robot_height, "obstacleHeightM": robot_height * height_fraction,
        "poses": len(angles),
        "obstacleCollisionPoses": {name: [i for i, pairs in enumerate(baseline, 1) if any(name in pair for pair in pairs)]
                                   for name in OBSTACLES},
        "interRobotCollisionPoses": [i for i, pairs in enumerate(baseline, 1)
                                     if any(all(name not in pair for name in OBSTACLES) for pair in pairs)],
        "collidingPoses": [{"pose": i, "pairs": pairs} for i, pairs in enumerate(baseline, 1) if pairs],
        "bounds": rows,
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--height-fraction", type=float, default=0.8)
    parser.add_argument("--robots", nargs="+", choices=tuple(LAYOUTS), default=tuple(LAYOUTS))
    parser.add_argument("--x", type=float)
    parser.add_argument("--y", type=float, default=0.0)
    parser.add_argument("--rounds", type=int, default=7)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 0 < args.height_fraction < 1 or args.rounds < 1:
        parser.error("Use a height fraction between 0 and 1 and at least one round.")
    output = dumps([measure(args.height_fraction, args.x, args.y, args.rounds, robot=robot)
                    for robot in args.robots], indent=2)
    if args.output:
        args.output.write_text(output + "\n", encoding="utf-8")
    else:
        print(output)


if __name__ == "__main__":
    main()
