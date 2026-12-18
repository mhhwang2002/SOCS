"""Solve one blocked two-ABB transfer in the narrowed SpotWeldCell door."""

from argparse import ArgumentParser
from itertools import pairwise
from json import dumps
from math import ceil, dist
from pathlib import Path
from time import perf_counter

from socs.collision_probe import CudaCollisionProbe
from socs.planning import UntimedMultiRobotRRTConnect
from socs.planning.rrt_connect import interpolate
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS

from .batched_rrt_demo import _case, _verify_path
from .ClearWeldPlan import opening_pair
from .door_weld import sample


START_REFERENCE = (0.0, 0.6)
EDGE_RESOLUTION = 0.003125


def measure(seeds):
    scene, model, home, goal = _case(2)
    robots = tuple(arm.edge for arm in opening_pair(.010))
    start = tuple(angle for edge, phase in zip(robots, START_REFERENCE, strict=True)
                  for angle in edge.angles(sample(edge, phase)[0]))
    planner = UntimedMultiRobotRRTConnect.from_scene(
        scene, kinematics=model, limits=JOINT_LIMITS*2, batch_size=4, edge_resolution=EDGE_RESOLUTION,
    )
    triangle_probe = CudaCollisionProbe(scene, kinematics=model)
    if any(triangle_probe.check_joint_batch((start, goal))) or not all(
        planner.edges_free(((start, start), (goal, goal)))
    ):
        raise RuntimeError("The transfer requires two collision-free endpoints.")
    checks = ceil(max(abs(a-b) for a, b in zip(start, goal, strict=True))/(EDGE_RESOLUTION/2))
    direct = [interpolate(start, goal, step/checks) for step in range(checks+1)]
    direct_hits = triangle_probe.check_joint_batch(direct)
    if not any(direct_hits) or planner.edge_free(start, goal):
        raise RuntimeError("The direct transfer must be blocked by both checks.")
    home_valid = planner.edge_free(home, home)
    trials = []
    for seed in seeds:
        before = perf_counter()
        path = planner.solve(start, goal, seed=seed, iterations=2500, shortcut_path=False)
        elapsed = perf_counter()-before
        verified = all(planner.edges_free(pairwise(path))) and _verify_path(triangle_probe, path, EDGE_RESOLUTION/2)
        if not verified:
            raise RuntimeError("The returned path failed independent verification.")
        movements = {"both": 0, "A_only": 0, "D_only": 0}
        for a, b in pairwise(path):
            first = a[:len(JOINT_LIMITS)] != b[:len(JOINT_LIMITS)]
            second = a[len(JOINT_LIMITS):] != b[len(JOINT_LIMITS):]
            movements["both" if first and second else "A_only" if first else "D_only"] += 1
        trials.append({
            "seed": seed, "planning_ms": elapsed*1000, "edges": len(path)-1,
            "movement_counts": movements, "joint_length_rad": sum(dist(a, b) for a,b in pairwise(path)),
            "verified": verified, "path": path,
        })
    return {
        "scene": scene["id"], "device": triangle_probe.device.name,
        "start_reference_phases_s": dict(zip(("A","D"), START_REFERENCE)),
        "original_home_svh_clear": home_valid, "start": start, "goal": goal,
        "direct_samples": len(direct), "direct_colliding_samples": sum(map(bool, direct_hits)),
        "edge_resolution_rad": EDGE_RESOLUTION, "verification_resolution_rad": EDGE_RESOLUTION/2,
        "trials": trials,
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=(7, 8, 9))
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = measure(args.seeds)
    if args.output:
        args.output.write_text(dumps(result, indent=2)+"\n", encoding="utf-8")
    for trial in result["trials"]:
        del trial["path"]
    print(dumps(result, indent=2))


if __name__ == "__main__":
    main()
