"""Compare RBF-SVR with LightGBM using the same warehouse seed split."""

from argparse import ArgumentParser
from itertools import product
from json import dumps, loads
from pathlib import Path
from statistics import mean

import numpy as np
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.svm import SVR


def fit(training, fields, settings):
    rows = [robot for candidate in training for robot in candidate["robots"]]
    inputs = [[robot["features"][key] for key in fields] for robot in rows]
    target = [robot["actual_remaining"] - robot["features"]["baseline_remaining"]
              for robot in rows]
    return make_pipeline(StandardScaler(), SVR(kernel="rbf", **settings)).fit(inputs, target)


def evaluate(model, candidates, fields):
    rows = []
    for candidate in candidates:
        robots = candidate["robots"]
        inputs = [[robot["features"][key] for key in fields] for robot in robots]
        baseline = np.array([robot["features"]["baseline_remaining"] for robot in robots])
        predicted = np.maximum(0., baseline + model.predict(inputs))
        errors = np.abs(predicted - [robot["actual_remaining"] for robot in robots])
        rows.append(dict(seed=candidate["seed"], candidate=candidate["candidate"],
                         predicted_max_s=float(max(predicted)), makespan=candidate["makespan"],
                         errors=errors.tolist()))
    selected = min(rows, key=lambda row: row["predicted_max_s"])
    best = min(rows, key=lambda row: row["makespan"])
    return dict(seed=selected["seed"], selected=selected["candidate"], best=best["candidate"],
                makespan=selected["makespan"], best_makespan=best["makespan"],
                regret_s=selected["makespan"] - best["makespan"], candidates=rows)


def metrics(results):
    return dict(
        mae_s=mean(error for case in results for row in case["candidates"]
                   for error in row["errors"]),
        mean_regret_s=mean(case["regret_s"] for case in results),
        best_selected=sum(case["regret_s"] == 0 for case in results),
    )


def run(dataset):
    groups = {}
    for row in dataset["data"]:
        groups.setdefault(row["seed"], []).append(row)
    training_seeds = dataset["training_seeds"]
    held_out = dataset["held_out_seeds"]
    training = [row for seed in training_seeds for row in groups[seed]]
    fields = tuple(training[0]["robots"][0]["features"])
    trials = []
    for c, epsilon, gamma in product((10., 50., 200.), (5., 15., 30.), ("scale", .1)):
        settings = dict(C=c, epsilon=epsilon, gamma=gamma)
        folds = [evaluate(fit([row for row in training if row["seed"] != seed],
                              fields, settings), groups[seed], fields)
                 for seed in training_seeds]
        trials.append(dict(settings=settings, **metrics(folds)))
    best_settings = min(trials, key=lambda r: (r["mean_regret_s"], r["mae_s"]))["settings"]
    model = fit(training, fields, best_settings)
    testing = [evaluate(model, groups[seed], fields) for seed in held_out]
    comparison = {}
    for name in ("free_flow", "gbm_with_routes"):
        baseline = dataset["models"][name]
        choices = baseline["choices"]["max"]
        comparison[name] = dict(mae_s=baseline["mae_s"], choices=choices,
                                mean_regret_s=mean(case["regret_s"] for case in choices),
                                best_selected=sum(case["regret_s"] == 0 for case in choices))
    comparison["rbf_svr"] = dict(**metrics(testing), choices=testing)
    return dict(training_seeds=training_seeds, held_out_seeds=held_out,
                settings=best_settings, cross_validation=trials, models=comparison)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    report = run(loads(args.dataset.read_text(encoding="utf-8")))
    args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
    print(report["settings"])
    for name, model in report["models"].items():
        print(name, {key: value for key, value in model.items() if key != "choices"})
        for row in model["choices"]:
            print({key: value for key, value in row.items() if key != "candidates"})


if __name__ == "__main__":
    main()
