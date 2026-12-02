"""Run one 30-robot warehouse policy using an offline delay model."""

from argparse import ArgumentParser
from json import dumps, loads
from math import inf
from pathlib import Path
from statistics import mean
from time import perf_counter

from .run_warehouse_route_lookahead import OBJECTIVES, run
from .warehouse_gbm_experiment import capture, train_delay


def main():
    import numpy as np

    parser = ArgumentParser(description=__doc__)
    parser.add_argument("objective", choices=OBJECTIVES)
    parser.add_argument("--training", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--collision-sample-interval", type=float, default=inf,
                        help="Periodic collision sampling in simulated seconds (default: event only).")
    parser.add_argument("--profile-first-dispatch", action="store_true",
                        help="Time the stages of the first rerouting decision, then stop.")
    parser.add_argument("--svr-settings", type=Path,
                        help="Use the RBF-SVR settings selected in the pilot report.")
    args = parser.parse_args()
    if not args.collision_sample_interval > 0:
        parser.error("--collision-sample-interval must be positive.")
    dataset = loads(args.training.read_text(encoding="utf-8"))
    seeds = dataset["training_seeds"]
    branches = [row for row in dataset["data"] if row["seed"] in seeds]
    training = [robot for row in branches for robot in row["robots"]]
    fields = tuple(training[0]["features"])
    if args.svr_settings:
        from .warehouse_svr_experiment import fit

        pilot = loads(args.svr_settings.read_text(encoding="utf-8"))
        if pilot["training_seeds"] != seeds:
            raise ValueError("The SVR pilot and policy run must use the same training seeds.")
        settings = pilot["settings"]
        regressor = fit(branches, fields, settings)
        predict = regressor.predict
        estimator = "rbf_svr"
    else:
        regressor = train_delay(training, fields)
        def predict(inputs):
            return regressor.predict(inputs, num_threads=1)
        estimator = "lightgbm"
        settings = None

    costs = dict(feature_seconds=0., predict_seconds=0.)

    def predictor(model, epoch, robot, travel):
        started = perf_counter()
        rows = tuple(capture(model, epoch, robot, travel=travel)["robots"].values())
        inputs = np.array([[row[key] for key in fields] for row in rows])
        baseline = np.array([row["baseline_remaining"] for row in rows])
        if args.profile_first_dispatch:
            costs["feature_seconds"] += perf_counter() - started
        prediction_started = perf_counter()
        correction = predict(inputs)
        if args.profile_first_dispatch:
            costs["predict_seconds"] += perf_counter() - prediction_started
        times = epoch + np.maximum(0., baseline + correction)
        tail = sorted(times)[-3:]
        return dict(predicted_max_s=float(tail[-1]), predicted_top3_mean_s=float(mean(tail)))

    result = run(args.objective, args.seed, dispatch_predictor=predictor,
                 sample_interval=args.collision_sample_interval,
                 profile_first_dispatch=args.profile_first_dispatch)
    if args.profile_first_dispatch:
        result["model_score_stages_seconds"] = costs
    result.update(route_evaluator=estimator, estimator_settings=settings,
                  training_seeds=seeds, training_rows=len(training),
                  training_robots=8, training_orders=16, devs_lookahead_seconds=0)
    args.report.write_text(dumps(result, indent=2) + "\n", encoding="utf-8")
    print({k: v for k, v in result.items()
           if k not in ("decisions", "per_robot", "first_dispatch")})


if __name__ == "__main__":
    main()
