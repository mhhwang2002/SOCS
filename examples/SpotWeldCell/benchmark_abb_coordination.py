"""Verify and rank the distinct coordination strategies in the four ABB layouts."""

from argparse import ArgumentParser
from dataclasses import asdict
from itertools import pairwise
from json import dumps
from math import dist
from pathlib import Path
from time import perf_counter

from socs.collision_probe import CudaCollisionProbe
from socs.planning import UntimedMultiRobotPlanner
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS

from .batched_rrt_demo import _verify_path
from .benchmark_untimed_abb_paths import stage_time
from .untimed_abb_layouts import LAYOUTS, make_layout


YIELD_COSTS = ("outbound_rad", "return_rad", "pass_start_s", "makespan_s")


def mark_frontier(candidates):
    """Compare structured yields across both robot orders, minimizing all four costs."""
    yields = [row for row in candidates if row["strategy"] == "yield_and_resume"]
    for row in yields:
        row["pareto"] = not any(
            all(other[k] <= row[k] for k in YIELD_COSTS)
            and any(other[k] < row[k] for k in YIELD_COSTS)
            for other in yields
        )


def measure(layout):
    scene, kinematics, start, goal, _ = make_layout(layout)
    planner = UntimedMultiRobotPlanner.from_scene(
        scene, kinematics=kinematics, limits=JOINT_LIMITS*2,
        batch_size=4, edge_resolution=.003125, sweep_resolution=.12,
    )
    plan = planner.plan(start, goal, deadline=perf_counter()+10)
    if plan.endpoint_bits != layout.bits or not plan.candidates:
        raise RuntimeError(f"Unexpected pattern or no candidate for {layout.name}.")
    verifier = CudaCollisionProbe(scene, kinematics=kinematics)
    candidates = []
    for candidate in plan.candidates:
        if not _verify_path(verifier, candidate.path, .0015625):
            raise RuntimeError(f"Fine mesh verification failed for {candidate.strategy} in {layout.name}.")
        durations = [stage_time(a,b) for a,b in pairwise(candidate.path)]
        candidates.append({
            "waypoints": [[asdict(point) for point in route] for route in candidate.waypoints],
            "strategy": candidate.strategy, "first_robot": candidate.first_robot,
            "waiting_pose": candidate.waiting_pose, "used_rrt": candidate.used_rrt,
            "makespan_s": sum(durations), "stage_duration_s": durations, "path_rad": candidate.path,
        })
        if candidate.strategy == "yield_and_resume":
            # Only the yielding arm moves outside the penultimate (passing) edge.
            path = candidate.path
            candidates[-1].update(
                yielding_robot=1-candidate.first_robot,
                outbound_rad=sum(dist(a, b) for a, b in pairwise(path[:-2])),
                return_rad=dist(path[-2], path[-1]),
                pass_start_s=sum(durations[:-2]),
            )
    mark_frontier(candidates)
    return {"scene": layout.name, "endpoint_bits": plan.endpoint_bits,
            "candidates": sorted(candidates, key=lambda r:r["makespan_s"])}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    rows = [measure(layout) for layout in LAYOUTS]
    if args.output:
        args.output.write_text(dumps(rows, indent=2)+"\n", encoding="utf-8")
    for row in rows:
        print(row["scene"], [(c["strategy"],c["first_robot"],round(c["makespan_s"],3))
                              for c in row["candidates"]])


if __name__ == "__main__":
    main()
