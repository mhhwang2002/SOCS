"""Compare standard and endpoint-pattern-biased Untimed RRT on the four ABB scenes."""

from argparse import ArgumentParser
from json import dumps
from pathlib import Path
from statistics import median
from time import perf_counter

from socs.collision_probe import CudaCollisionProbe
from socs.planning import UntimedMultiRobotRRTConnect
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS

from .batched_rrt_demo import _verify_path
from .benchmark_untimed_abb_paths import time_optimal_subsequence
from .untimed_abb_layouts import LAYOUTS, make_layout


def compare(layout, seeds, iterations, timeout):
    scene, model, start, goal, _ = make_layout(layout)
    planner = UntimedMultiRobotRRTConnect.from_scene(
        scene, kinematics=model, limits=JOINT_LIMITS*2, batch_size=4,
        step=.30, edge_resolution=.003125, sweep_resolution=.12,
    )
    verifier = CudaCollisionProbe(scene, kinematics=model)
    assert planner.edges_free(((start,start),(goal,goal),(start,goal))) == (True,True,False)
    assert not any(verifier.check_joint_batch((start,goal)))
    bits = planner.endpoint_pattern(start, goal)
    if bits != layout.bits:
        raise RuntimeError(f"{layout.name} has unexpected endpoint pattern {bits}.")
    rows = []
    for i, seed in enumerate(seeds):
        for bias in ((False, True) if i%2 == 0 else (True, False)):
            # Equal first-path budget and fixed-pose cache state for each run.
            planner._fixed_tree.cache_clear()
            before = perf_counter()
            run = {"seed": seed, "pattern_bias": bias}
            try:
                path = planner.solve(start, goal, seed=seed, iterations=iterations,
                                     shortcut_path=False, deadline=before+timeout, pattern_bias=bias)
            except TimeoutError:
                run.update(status="timeout")
            except RuntimeError as error:
                if not str(error).startswith("No path found within "):
                    raise
                run.update(status="iteration_limit")
            else:
                run.update(status="found", first_path_ms=(perf_counter()-before)*1000)
                if _verify_path(verifier,path,.0015625):
                    run["status"] = "verified"
                    run["raw_path"] = path
                else:
                    run["status"] = "fine_mesh_rejected"
            rows.append(run)

    # Apply identical offline time ranking to both methods after all timed searches.
    for run in rows:
        if run["status"] != "verified":
            continue
        path = run.pop("raw_path")
        best, duration = time_optimal_subsequence(path, planner.edge_free)
        if not _verify_path(verifier,best,.0015625):
            best, duration = time_optimal_subsequence(path, lambda a,b: False)
        run.update(makespan_s=duration, path_rad=best)

    summary = {}
    for label, bias in (("baseline", False), ("pattern", True)):
        verified = [row for row in rows if row["pattern_bias"] == bias and row["status"] == "verified"]
        best = min(verified, key=lambda row:row["makespan_s"], default=None)
        summary[label] = {
            "successful": len(verified), "attempts": len(seeds),
            "median_first_path_ms": median(row["first_path_ms"] for row in verified) if verified else None,
            "best_makespan_s": best["makespan_s"] if best else None,
            "best_seed": best["seed"] if best else None,
        }
    return {"scene": layout.name, "endpoint_bits": bits, "device": verifier.device.name,
            "iterations": iterations, "timeout_s": timeout, "summary": summary, "trials": rows}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, nargs="+", default=(7,8,9,10,11))
    parser.add_argument("--iterations", type=int, default=2500)
    parser.add_argument("--timeout", type=float, default=10.)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.iterations < 1 or args.timeout <= 0:
        parser.error("Use positive search budgets.")
    rows = []
    for layout in LAYOUTS:
        row = compare(layout,args.seeds,args.iterations,args.timeout)
        rows.append(row)
        print(layout.name, row["endpoint_bits"], row["summary"], flush=True)
        if args.output:
            args.output.write_text(dumps(rows,indent=2)+"\n",encoding="utf-8")


if __name__ == "__main__":
    main()
