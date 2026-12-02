"""Learn zero-lookahead completion delays on held-out warehouse order seeds."""

from argparse import ArgumentParser
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from itertools import pairwise
from json import dumps, loads
from math import dist
from pathlib import Path
from statistics import mean
from time import perf_counter

from .run_crossing_energy_comparison import DEFAULT_CONFIG
from .warehouse_dispatch_route_experiment import predict_completion, run


def capture(model, epoch, selected_robot, *, travel=None):
    controller = model.controller
    roadmap = controller.roadmap
    baseline = predict_completion(model, epoch, travel=travel)["predicted_finish_s"]
    routes = {name: set(pairwise(path.vertices[roadmap.robots[name]["released_progress"].segment:]))
              for name, path in roadmap.paths.items()}
    flow = Counter(arc for arcs in routes.values() for arc in arcs)
    status_counts = Counter(controller.robot_status.values())
    rows = {}
    for name, status in controller.robot_status.items():
        arcs = routes[name]
        opposite = [flow[b, a] for a, b in arcs]
        same = [flow[arc] - 1 for arc in arcs]
        rows[name] = {
            "baseline_remaining": baseline[name] - epoch,
            "selected_robot": name == selected_robot,
            "time": epoch,
            "pending": len(controller.pending_orders),
            "stations_reserved": len(controller.station_reservations),
            "waiting_station": status_counts["waiting_station"],
            "waiting_return_route": status_counts["waiting_return_route"],
            **{f"phase_{phase}": status == phase for phase in (
                "idle", "home", "to_home", "to_rack", "waiting_station", "lifting",
                "waiting_station_route", "to_station", "processing",
                "waiting_return_route", "returning", "lowering")},
            "route_remaining_m": sum(dist(a, b) for a, b in arcs),
            "route_same_max": max(same, default=0),
            "route_opposite_max": max(opposite, default=0),
            "route_same_pair_m": sum(dist(*arc) * (flow[arc] - 1) for arc in arcs),
            "route_opposite_pair_m": sum(dist(a, b) * flow[b, a] for a, b in arcs),
            "route_fleet_shared_arcs": sum(count > 1 for count in flow.values()),
        }
    return dict(epoch=epoch, robots=rows)


def collect(seed):
    config = loads(DEFAULT_CONFIG.read_text(encoding="utf-8-sig"))
    experiment = run(8, 16, seed, config, capture_features=capture)
    rows = []
    for label, candidate in experiment["candidates"].items():
        if "error" in candidate:
            continue
        features = candidate["dispatch_features"]
        epoch = features["epoch"]
        if epoch != experiment["dispatch"]["time"]:
            raise RuntimeError("Zero-lookahead input was captured after dispatch.")
        finishes = candidate["completion_prediction"]["actual_finish_s"]
        rows.append(dict(seed=seed, candidate=label, makespan=candidate["makespan"],
                         energy_wh=candidate["fleet_wh"], robots=[
            dict(name=name, features=values,
                 actual_remaining=max(0., finishes.get(name, epoch) - epoch))
            for name, values in features["robots"].items()
        ]))
    if len(rows) < 2:
        raise RuntimeError(f"Seed {seed} has fewer than two completed candidate runs.")
    print(f"Seed {seed}: {len(rows)} completed branches", flush=True)
    return rows


def train_delay(training, fields, *, inputs=None, coordinate_columns=0):
    import lightgbm as lgb
    import numpy as np

    if inputs is None:
        inputs = np.array([[r["features"][key] for key in fields] for r in training], dtype=float)
    target = [r["actual_remaining"] - r["features"]["baseline_remaining"] for r in training]
    return lgb.train(
        dict(objective="regression_l1", num_leaves=7, min_data_in_leaf=12,
             learning_rate=.05, num_threads=1, verbosity=-1, seed=0),
        lgb.Dataset(inputs, label=target, feature_name=[
            *fields, *(f"coordinate_{i}" for i in range(coordinate_columns))]), num_boost_round=60,
    )


def compare(records, holdout):
    import numpy as np

    training = [robot for r in records if r["seed"] not in holdout for robot in r["robots"]]
    testing = [r for r in records if r["seed"] in holdout]
    columns = list(training[0]["features"])
    predictions = {}
    for label, fields in (
        ("free_flow", ()),
        ("gbm_without_route_overlap", tuple(k for k in columns if not k.startswith("route_"))),
        ("gbm_with_routes", tuple(columns)),
    ):
        model = train_delay(training, fields) if fields else None
        rows = []
        for candidate in testing:
            robots = candidate["robots"]
            base = np.array([r["features"]["baseline_remaining"] for r in robots])
            if model is not None:
                inputs = np.array([[r["features"][key] for key in fields] for r in robots])
                base += model.predict(inputs, num_threads=1)
            base = np.maximum(0., base)
            rows.append(dict(seed=candidate["seed"], candidate=candidate["candidate"],
                             actual_makespan=candidate["makespan"],
                             max=float(max(base)), top3=float(mean(sorted(base)[-3:])),
                             errors=[float(abs(value - robot["actual_remaining"]))
                                     for value, robot in zip(base, robots)]))
        choices = {}
        for objective in ("max", "top3"):
            choices[objective] = []
            for seed in sorted(holdout):
                candidates = [r for r in rows if r["seed"] == seed]
                selected = min(candidates, key=lambda r: r[objective])
                best = min(candidates, key=lambda r: r["actual_makespan"])
                choices[objective].append(dict(seed=seed, selected=selected["candidate"],
                    best=best["candidate"], makespan=selected["actual_makespan"],
                    best_makespan=best["actual_makespan"],
                    regret_s=selected["actual_makespan"] - best["actual_makespan"]))
        predictions[label] = dict(mae_s=mean(e for r in rows for e in r["errors"]),
                                  choices=choices, candidates=rows)
    return predictions


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=10)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    if args.seeds < 4 or args.workers < 1:
        parser.error("Use at least four seeds and one worker.")
    started = perf_counter()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        records = [row for group in pool.map(collect, range(args.seeds)) for row in group]
    holdout = set(range(args.seeds - 2, args.seeds))
    result = compare(records, holdout)
    args.report.write_text(dumps(dict(training_seeds=list(range(args.seeds - 2)),
                                     held_out_seeds=sorted(holdout), data=records,
                                     models=result, wall_seconds=perf_counter() - started),
                                 indent=2) + "\n", encoding="utf-8")
    for name, values in result.items():
        print(name, round(values["mae_s"], 2), values["choices"])


if __name__ == "__main__":
    main()
