"""Find and compare timed Untimed RRT-Connect paths in the four ABB layouts."""

from argparse import ArgumentParser
from itertools import pairwise
from json import dumps
from math import inf
from pathlib import Path
from time import perf_counter

from socs.collision_probe import CudaCollisionProbe
from socs.planning import UntimedMultiRobotRRTConnect
from socs.robots.mobile.motion import StraightProfile
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS, SIM_ACCELERATION_LIMITS, SPEED_LIMITS

from .batched_rrt_demo import _verify_path
from .untimed_abb_layouts import LAYOUTS, folded_detour, make_layout, sample_edge


class SegmentedSweepPlanner(UntimedMultiRobotRRTConnect):
    """Use a single SVH of short sweep segments over the entire candidate edge."""

    def _build_svh(self, robot, start, end):
        path = sample_edge(start, end, .12)
        return self._svh.build(self._sweepers[robot].compute(path))


def stage_profile(start, end):
    """Minimum rest-to-rest time on a straight joint-space edge with common progress."""
    velocity, acceleration = inf, inf
    for a, b, vmax, amax in zip(start, end, SPEED_LIMITS*2, SIM_ACCELERATION_LIMITS*2, strict=True):
        delta = abs(b-a)
        if delta:
            velocity = min(velocity, vmax/delta)
            acceleration = min(acceleration, amax/delta)
    if velocity == inf:
        return None
    return StraightProfile(1., acceleration, acceleration, velocity)


def stage_time(start, end):
    profile = stage_profile(start, end)
    return profile.duration if profile else 0.


def time_optimal_subsequence(path, edge_free):
    """Find the minimum stop-to-stop time within the ordered waypoint graph."""
    costs = [0.]
    parents = [-1]
    for right in range(1,len(path)):
        candidates = sorted((costs[left]+stage_time(path[left],path[right]), left)
                            for left in range(right))
        for cost,left in candidates:
            # Consecutive edges were approved by the planner.
            if left == right-1 or edge_free(path[left],path[right]):
                costs.append(cost)
                parents.append(left)
                break
    route = []
    node = len(path)-1
    while node >= 0:
        route.append(path[node])
        node = parents[node]
    return tuple(reversed(route)), costs[-1]


def measure(layout, seeds, timeout):
    scene, model, start, goal, _ = make_layout(layout)
    planner = SegmentedSweepPlanner.from_scene(
        scene, kinematics=model, limits=JOINT_LIMITS*2, edge_resolution=.003125,
        step=.30, batch_size=4,
    )
    verifier = CudaCollisionProbe(scene, kinematics=model)
    if planner.edges_free(((start,start),(goal,goal),(start,goal))) != (True,True,False):
        raise RuntimeError(f"Unexpected endpoints or direct edge in {layout.name}.")
    verifier.check_joint_batch((start,goal))
    rows = []
    n = len(JOINT_LIMITS)
    strategies = [(seed, "compound", ()) for seed in seeds]
    for label, mid in (("A_then_B", (*goal[:n], *start[n:])),
                       ("B_then_A", (*start[:n], *goal[n:]))):
        if planner.edge_free(mid, mid):
            strategies.append((seeds[0], label, (mid,)))
    if layout.name == "mutual_goal_detour":
        strategies.append((seeds[0], "folded_reference_guides", folded_detour(start, goal)[1:-1]))
    for seed, strategy, via in strategies:
        before = perf_counter()
        try:
            points = (start, *via, goal)
            path = (start,)
            for a, b in pairwise(points):
                path += planner.solve(a, b, seed=seed, iterations=2500,
                                      shortcut_path=False, deadline=before+timeout)[1:]
        except TimeoutError:
            rows.append({"seed": seed, "strategy": strategy, "status": "timeout"})
            continue
        except RuntimeError as error:
            if str(error) != "No path found within 2500 RRT iterations.":
                raise
            rows.append({"seed": seed, "strategy": strategy, "status": "iteration_limit"})
            continue
        found = perf_counter()
        best, duration = time_optimal_subsequence(path, planner.edge_free)
        optimized = perf_counter()
        if not _verify_path(verifier,best,.0015625):
            rows.append({"seed": seed, "strategy": strategy, "status": "rejected_by_fine_mesh_check"})
            continue
        times = [stage_time(a,b) for a,b in pairwise(best)]
        rows.append({
            "seed": seed, "strategy": strategy, "status": "verified", "planning_ms": (found-before)*1000,
            "shortcut_ms": (optimized-found)*1000, "original_edges": len(path)-1,
            "edges": len(best)-1, "raw_makespan_s": sum(stage_time(a,b) for a,b in pairwise(path)),
            "makespan_s": duration, "stage_duration_s": times, "path_rad": best,
        })
    verified = [r for r in rows if r["status"] == "verified"]
    if not verified:
        raise RuntimeError(f"No verified path for {layout.name}.")
    best = min(verified, key=lambda r:r["makespan_s"])
    return {"scene": layout.name, "device": verifier.device.name, "timeout_s": timeout,
            "best_seed": best["seed"], "best_strategy": best["strategy"], "trials": rows}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=(7, 8, 9, 10, 11))
    parser.add_argument("--timeout", type=float, default=10.)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("Use a positive planning timeout.")
    results = []
    for layout in LAYOUTS:
        result = measure(layout, args.seeds, args.timeout)
        results.append(result)
        if args.output:
            args.output.write_text(dumps(results, indent=2)+"\n", encoding="utf-8")
        print(layout.name, (result["best_seed"], result["best_strategy"]), [
            (r["seed"], r["strategy"], round(r["makespan_s"],3), round(r["planning_ms"],1), r["edges"])
            if r["status"] == "verified" else (r["seed"],r["strategy"],r["status"]) for r in result["trials"]
        ], flush=True)


if __name__ == "__main__":
    main()
