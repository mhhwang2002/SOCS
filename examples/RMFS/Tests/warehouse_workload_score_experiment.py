"""Compare the current-leg and remaining-work LightGBM routing scores."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from json import dumps, loads
from pathlib import Path
from statistics import mean

import lightgbm as lgb
import numpy as np

from . import warehouse_image_model_experiment as pilot
from .warehouse_dispatch_route_experiment import free_flow_travel, predict_completion
from .warehouse_gbm_experiment import train_delay
from .warehouse_image_grid_experiment import replay


def collect(job):
    decision, model_text, fields = job
    estimator = lgb.Booster(model_str=model_text)
    travel = None

    def capture(model, epoch, selected):
        nonlocal travel
        scene = pilot.capture(model, epoch, selected)
        rows = scene["numeric"]
        inputs = np.array([[row[field] for field in fields] for row in rows.values()])
        delays = estimator.predict(inputs, num_threads=1)
        remaining = {name: max(0., row["baseline_remaining"] + float(delay))
                     for (name, row), delay in zip(rows.items(), delays)}
        if travel is None:
            travel = free_flow_travel(model.controller.roadmap.layout)
        tail = predict_completion(model, epoch, travel=travel, leg_remaining=remaining)
        return dict(current_leg_max=max(remaining[name] for name in decision["related"]),
                    current_leg_all_max=max(remaining.values()), predicted_finish_s=tail["predicted_max_s"],
                    predicted_last_robot=tail["predicted_last_robot"])

    candidates = decision["candidates"]
    scores = replay((decision["seed"], decision["decision"],
                     [row["candidate"] for row in candidates]), capture)
    best = min(row["makespan"] for row in candidates)
    for row in candidates:
        score = scores[row["candidate"]]
        if abs(row["predicted"] - score["current_leg_max"]) > 1e-7:
            raise RuntimeError("Current-leg score differs from the matched diagnostic.")
        score["makespan"] = row["makespan"]
        score["regret_s"] = row["makespan"] - best
    choices = {field: min(scores, key=lambda label: scores[label][field])
               for field in ("current_leg_max", "current_leg_all_max", "predicted_finish_s")}
    return dict(seed=decision["seed"], decision=decision["decision"], scores=scores, choices=choices)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--diagnostic", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    records = loads(args.dataset.read_text(encoding="utf-8"))
    source = loads(args.diagnostic.read_text(encoding="utf-8"))
    fields = tuple(field for field in next(iter(records[0]["features"].values()))
                   if field != "is_dispatch_robot")
    training = [dict(features=features, actual_remaining=row["labels"][name])
                for row in records if row["seed"] in pilot.SPLITS["train"]
                for name, features in row["features"].items()]
    model_text = train_delay(training, fields).model_to_string()
    with ProcessPoolExecutor(max_workers=5) as pool:
        decisions = list(pool.map(collect, ((row, model_text, fields) for row in source["decisions"])))
    metrics = {}
    for field in decisions[0]["choices"]:
        regrets = [row["scores"][row["choices"][field]]["regret_s"] for row in decisions]
        metrics[field] = dict(mean_regret_s=mean(regrets), optimal_choices=sum(r < 1e-7 for r in regrets))
    report = dict(robots=8, orders=16, training_rows=len(training), metrics=metrics, decisions=decisions)
    args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
    print(metrics)


if __name__ == "__main__":
    main()
