"""Compare matched LightGBM routing policies over full warehouse runs."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor, as_completed
from json import dumps, loads
from math import isfinite
from pathlib import Path

from .warehouse_online_leg_learning import DEFAULT_CONFIG, simulate


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=2)
    features = parser.add_mutually_exclusive_group()
    features.add_argument("--time-overlap", action="store_true",
                        help="Compare A+B+C time overlap instead of the spatial grid.")
    features.add_argument("--endpoints", action="store_true",
                          help="Compare current and goal coordinates instead of the spatial grid.")
    features.add_argument("--intersections", action="store_true",
                          help="Compare endpoint coordinates with and without crossing coordinates.")
    features.add_argument("--reverse-overlap", action="store_true",
                          help="Compare with and without the first reverse-direction shared section.")
    features.add_argument("--reverse-traffic-state", action="store_true",
                          help="Add motion, approval and FIFO state to first reverse overlap.")
    features.add_argument("--workload-score", action="store_true",
                          help="Compare current-leg and workload completion scoring.")
    features.add_argument("--energy-tolerances", nargs="+", type=float,
                          help="Test free-flow energy selection within these time tolerances in seconds.")
    args = parser.parse_args()
    if args.energy_tolerances and any(not isfinite(t) or t < 0 for t in args.energy_tolerances):
        parser.error("Energy tolerances must be finite and nonnegative.")
    config = loads(DEFAULT_CONFIG.read_text(encoding="utf-8-sig"))
    size = dict(robots=30, orders=100)
    option, label, prefix = (("time_overlap", "time_overlap", "overlap_") if args.time_overlap
                             else ("spatial_grid", "grid", "grid_"))
    if args.endpoints:
        option, label, prefix = "endpoints", "endpoints", "endpoint_"
    if args.reverse_overlap:
        option, label, prefix = "reverse_overlap", "reverse_overlap", "reverse_section_"
    if args.workload_score:
        option, label, prefix = "workload_score", "workload_score", None
    if args.energy_tolerances:
        option, label, prefix = "energy_tolerance_s", "energy_tiebreak", None
    shared_options = {}
    baseline_features = "numeric"
    if args.reverse_traffic_state:
        option, label, prefix = "reverse_traffic_state", "reverse_traffic_state", "traffic_state_"
        shared_options = {"reverse_overlap": True}
        baseline_features = "numeric+first_reverse_section"
    if args.intersections:
        option, label, prefix = "intersections", "intersections", "intersection_"
        shared_options = {"endpoints": True}
        baseline_features = "numeric+endpoints"
    report = dict(**size, training_seeds=[0, 1], test_seeds=[8, 9], animation=False,
                  policy=["allow", "allow"], added_features=None if prefix is None else label,
                  training_runs={}, results={}, baseline_features=baseline_features)
    if args.workload_score:
        report["scores"] = ["current_leg_max", "estimated_workload_finish_max"]
    if args.energy_tolerances:
        report["scores"] = ["current_leg_max", "minimum_free_flow_wh"]
        report["energy_tolerances_s"] = list(dict.fromkeys(args.energy_tolerances))

    def save():
        args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")

    training = {}
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        training_options = {} if args.energy_tolerances else {option: True}
        jobs = {pool.submit(simulate, seed, config, **size, **shared_options, **training_options): seed
                for seed in report["training_seeds"]}
        for future in as_completed(jobs):
            seed = jobs[future]
            result = future.result()
            rows = result["feedback_rows"]
            report["training_runs"][seed] = dict(rows=len(rows), wall_seconds=result["wall_seconds"],
                                                   completed_orders=result["completed_orders"])
            print(f"Training seed {seed}: {len(rows)} labeled rows", flush=True)
            training[seed] = rows
            save()
        augmented = [row for seed in report["training_seeds"] for row in training[seed]]
        baseline = (augmented if prefix is None else
                    [dict(row, features={k: v for k, v in row["features"].items()
                                         if not k.startswith(prefix)}) for row in augmented])
        tests = [("baseline", False, baseline), (label, True, augmented)]
        if args.energy_tolerances:
            tests = [("baseline", None, baseline), *(
                (f"energy_{tolerance:g}s", tolerance, augmented)
                for tolerance in report["energy_tolerances_s"])]
        jobs = {pool.submit(simulate, seed, config, **size, kind="lightgbm",
                            offline=data, **shared_options, **{option: value}): f"{name}_seed_{seed}"
                for name, value, data in tests for seed in report["test_seeds"]}
        for future in as_completed(jobs):
            name = jobs[future]
            try:
                result = future.result()
            except RuntimeError as error:
                result = {"error": str(error)}
            result.pop("feedback_rows", None)
            report["results"][name] = result
            print(name, {key: result[key] for key in ("makespan", "fleet_wh", "wall_seconds", "error")
                         if key in result}, flush=True)
            save()
    if any("error" in result for result in report["results"].values()):
        raise RuntimeError("A comparison run failed. See the report.")


if __name__ == "__main__":
    main()
