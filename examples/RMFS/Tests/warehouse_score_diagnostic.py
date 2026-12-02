"""Separate current-leg prediction errors from the choice of routing objective."""

from argparse import ArgumentParser
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from json import dumps, loads
from pathlib import Path
from statistics import mean

import numpy as np

from . import warehouse_image_model_experiment as pilot
from .warehouse_gbm_experiment import train_delay
from .warehouse_image_grid_experiment import replay


TOLERANCE = 1e-7


def capture(model, epoch, selected):
    scene = pilot.capture(model, epoch, selected)
    road = model.controller.roadmap
    return selected, {name: road.remaining_subpath(name).coordinates()
                      for name in scene["active_legs"]}


def collect(job):
    scenes = replay(job, capture)
    selected = next(iter(scenes.values()))[0]
    candidate_nodes = {node for _, paths in scenes.values() for node in paths[selected]}
    return sorted({selected, *(name for _, paths in scenes.values() for name, path in paths.items()
                              if not candidate_nodes.isdisjoint(path))})


def diagnose(group, related, estimator, fields):
    candidates = []
    for row in group:
        if not set(related) <= row["labels"].keys():
            raise ValueError("A related robot is missing its observed completion time.")
        inputs = np.array([[row["features"][name][field] for field in fields] for name in related])
        delays = estimator.predict(inputs, num_threads=1)
        predicted = {name: max(0., row["features"][name]["baseline_remaining"] + float(delay))
                     for name, delay in zip(related, delays)}
        observed = {name: row["labels"][name] for name in related}
        candidates.append(dict(candidate=row["candidate"], predicted=max(predicted.values()),
                               observed=max(observed.values()), makespan=row["makespan"],
                               predicted_by_robot=predicted, observed_by_robot=observed))
    predicted, observed, best = (min(candidates, key=lambda item: item[field])
                                 for field in ("predicted", "observed", "makespan"))
    return dict(
        seed=group[0]["seed"], decision=group[0]["decision"], related=related, candidates=candidates,
        predicted_choice=predicted["candidate"], observed_choice=observed["candidate"],
        makespan_choice=best["candidate"],
        prediction_mismatch=predicted["observed"] > observed["observed"] + TOLERANCE,
        objective_mismatch=observed["makespan"] > best["makespan"] + TOLERANCE,
        predicted_regret_s=predicted["makespan"] - best["makespan"],
        observed_regret_s=observed["makespan"] - best["makespan"],
        prediction_effect_s=predicted["makespan"] - observed["makespan"],
    )


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=5)
    args = parser.parse_args()
    records = loads(args.dataset.read_text(encoding="utf-8"))
    fields = tuple(field for field in next(iter(records[0]["features"].values()))
                   if field != "is_dispatch_robot")
    training = [dict(features=features, actual_remaining=row["labels"][name])
                for row in records if row["seed"] in pilot.SPLITS["train"]
                for name, features in row["features"].items()]
    estimator = train_delay(training, fields)
    groups = defaultdict(list)
    for row in records:
        if row["seed"] in pilot.SPLITS["test"]:
            groups[row["seed"], row["decision"]].append(row)
    jobs = [(seed, decision, [row["candidate"] for row in rows])
            for (seed, decision), rows in groups.items()]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = [diagnose(group, related, estimator, fields)
                   for group, related in zip(groups.values(), pool.map(collect, jobs))]
    counts = dict(both=0, prediction_only=0, objective_only=0, neither=0)
    for row in results:
        p, o = row["prediction_mismatch"], row["objective_mismatch"]
        counts["both" if p and o else "prediction_only" if p else "objective_only" if o else "neither"] += 1
    means = {field: mean(row[field] for row in results)
             for field in ("predicted_regret_s", "observed_regret_s", "prediction_effect_s")}
    report = dict(robots=8, orders=16, training_seeds=pilot.SPLITS["train"],
                  test_seeds=pilot.SPLITS["test"], training_rows=len(training),
                  counts=counts, means=means, decisions=results)
    args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
    print(counts, means)


if __name__ == "__main__":
    main()
