"""Compare serial and batched RRT-Connect on SpotWeldCell ABB transfers."""

from argparse import ArgumentParser
from itertools import pairwise
from json import dumps, loads
from math import ceil, dist
from pathlib import Path
from statistics import median
from time import perf_counter

from socs.collision_probe import create_collision_probe
from socs.collision_probe.benchmark_mesh import abb_input, box_item, mesh_item
from socs.collision_probe.kinematics import KinematicFrame, KinematicModel
from socs.planning import BatchedRRTConnect, rrt_connect
from socs.planning.rrt_connect import interpolate
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS

from .ClearWeldPlan import opening_pair
from .door_weld import ASSET, AXES, EDGES, door_gun, fixture_obstacles, link_meshes, sample, scaled


EDGE_RESOLUTION = .00625


def _door_scene(edges, obstacles):
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    meshes = link_meshes(geometry)
    robots, frames, excluded = [], [], []
    boxes = []
    for name, box in obstacles:
        item = box_item(name, (0, 0, 0), scaled(box.half_sizes, 2))
        item["transform"] = {"origin": box.center, "basis": box.axes}
        boxes.append(item)

    for edge in edges:
        links = []
        for i, (vertices, triangles) in enumerate(meshes):
            identifier = f"{edge.name}.link{i}"
            parent = links[-1]["id"] if links else None
            links.append(mesh_item(identifier, parent, [
                tuple(scaled(vertices[vertex], edge.scale) for vertex in face) for face in triangles
            ]))
            if parent is None:
                # The base is bolted to its own pedestal or overhead beam.
                axes = tuple(edge.mount_vector(axis) for axis in ((0, 1, 0), (-1, 0, 0), (0, 0, 1)))
                frames.append(KinematicFrame(identifier, None, edge.base, tuple(zip(*axes))))
                excluded.extend((identifier, name) for name, _ in obstacles if name.startswith(f"{edge.name} "))
            else:
                offset, axis = geometry["joints"][i - 1]
                frames.append(KinematicFrame(identifier, parent, scaled(offset, edge.scale), axis=AXES[axis]))

        parent = links[-1]["id"]
        gun_scale = edge.scale * edge.gun_scale
        gun_faces = [face for name, center, size, _ in door_gun(0)
                     for face in box_item(name, scaled(center, gun_scale), scaled(size, gun_scale))["triangles"]]
        gun_id = f"{edge.name}.gun"
        links.append(mesh_item(gun_id, parent, gun_faces))
        frames.append(KinematicFrame(gun_id, parent))
        robots.append({"links": links})

    return {"robots": robots, "obstacles": boxes, "excluded_pairs": excluded}, KinematicModel(frames)


def _case(robots):
    if robots == 1:
        scene, _, model, angles = abb_input(True, with_kinematics=True)
        return scene, model, angles[0], angles[-1]
    if robots == 2:
        pair = opening_pair(.010)
        edges = tuple(arm.edge for arm in pair)
        obstacles = pair[0].obstacles
    else:
        edges, obstacles = EDGES, fixture_obstacles()
    scene, model = _door_scene(edges, obstacles)
    scene["id"] = f"door_transfer_{robots}_arms"
    # All four robots reaching their first weld approach together would
    # collide. Use staged targets along the original first approach.
    phases = (1.2, 1.2) if robots == 2 else (.6, 1.2, .6, 1.2)
    scene["goalApproachSeconds"] = {edge.name: phase for edge, phase in zip(edges, phases, strict=True)}
    start = tuple(angle for edge in edges for angle in edge.angles(edge.start_home))
    goal = tuple(angle for edge, phase in zip(edges, phases, strict=True)
                 for angle in edge.angles(sample(edge, phase)[0]))
    return scene, model, start, goal


def _verify_path(probe, path, resolution):
    poses = []
    for start, end in pairwise(path):
        steps = max(1, ceil(max(abs(b - a) for a, b in zip(start, end, strict=True)) / resolution))
        poses.extend(interpolate(start, end, i / steps) for i in range(steps + 1))
    return not any(probe.check_joint_batch(poses, "triangles", "first_detection"))


def _paired_summary(trials):
    passed = {method: {trial["seed"]: trial for trial in trials
                       if trial["planner"] == method and trial["warpRefinedValid"]}
              for method in ("serial", "batched")}
    seeds = sorted(passed["serial"].keys() & passed["batched"].keys())
    paired = {"seeds": seeds}
    for method, results in passed.items():
        paired[method] = {
            "medianMs": median(results[seed]["ms"] for seed in seeds) if seeds else None,
            "medianLengthRad": median(results[seed]["lengthRad"] for seed in seeds) if seeds else None,
        }
    return paired


def compare(robots, seeds, batch_size, iterations, resolution=EDGE_RESOLUTION):
    seeds = tuple(seeds)
    scene, model, start, goal = _case(robots)
    probe = create_collision_probe(scene, kinematics=model, collision_block_dim=512)
    endpoints = probe.check_joint_batch((start, goal), "triangles")
    if any(endpoints):
        raise ValueError(f"{scene['id']} has a colliding endpoint: {endpoints}")
    limits = JOINT_LIMITS * robots
    planner = BatchedRRTConnect(probe, limits=limits, batch_size=batch_size, edge_resolution=resolution)
    straight_free = planner.edge_free(start, goal)
    trials = []
    for seed in seeds:
        methods = ("serial", "batched") if seed % 2 else ("batched", "serial")
        for method in methods:
            before = perf_counter()
            try:
                if method == "serial":
                    path = rrt_connect(start, goal, planner.edge_free, limits=limits, seed=seed,
                                       iterations=iterations, shortcut_path=False)
                else:
                    path = planner.solve(start, goal, seed=seed, iterations=iterations, shortcut_path=False)
            except RuntimeError as error:
                if not str(error).startswith("No path found within "):
                    raise
                path = ()
            elapsed_ms = (perf_counter() - before) * 1000
            trials.append({
                "seed": seed, "planner": method, "ms": elapsed_ms, "found": bool(path),
                "waypoints": len(path), "lengthRad": sum(dist(a, b) for a, b in pairwise(path)) if path else None,
                "warpRefinedValid": _verify_path(probe, path, resolution / 2) if path else False,
            })
    summary = {}
    for method in ("serial", "batched"):
        successes = [trial for trial in trials if trial["planner"] == method and trial["found"]]
        summary[method] = {
            "found": len(successes),
            "warpRefinedValid": sum(trial["warpRefinedValid"] for trial in successes),
            "medianMs": median(trial["ms"] for trial in successes) if successes else None,
            "medianLengthRad": median(trial["lengthRad"] for trial in successes) if successes else None,
        }
    return {"scene": scene["id"], "robots": robots, "dof": len(start), "straightFree": straight_free,
            "goalApproachSeconds": scene.get("goalApproachSeconds"),
            "batchSize": batch_size, "seeds": list(seeds), "iterations": iterations,
            "edgeResolutionRad": resolution, "refinedResolutionRad": resolution / 2,
            "device": probe.device.name, "collisionBlockDim": probe.collision_block_dim,
            "summary": summary, "pairedRefined": _paired_summary(trials), "trials": trials}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--robots", type=int, nargs="+", choices=(1, 2, 4), default=(1, 2, 4))
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--seeds", type=int, default=10)
    parser.add_argument("--batch-size", type=int, default=4)
    parser.add_argument("--iterations", type=int, default=2500)
    parser.add_argument("--resolution", type=float, default=EDGE_RESOLUTION, help="Maximum joint sample spacing in radians.")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if min(args.seeds, args.batch_size, args.iterations) < 1:
        parser.error("Use positive counts for seeds, batch size, and iterations.")
    import warp as wp

    wp.config.log_level = wp.LOG_ERROR
    results = [compare(robots, range(args.seed, args.seed + args.seeds), args.batch_size,
                       args.iterations, args.resolution)
               for robots in args.robots]
    output = dumps(results, indent=2)
    if args.output:
        args.output.write_text(output + "\n", encoding="utf-8")
    else:
        print(output)


if __name__ == "__main__":
    main()
