"""Evaluate two ensembles on the archived matched warehouse cases."""

from argparse import ArgumentParser
from json import dumps, loads
from pathlib import Path
from statistics import mean

import numpy as np

from . import warehouse_image_model_experiment as pilot


def blend(numeric, image, weight):
    return [{name: weight * estimate + (1 - weight) * visual[name]
             for name, estimate in row.items()} for row, visual in zip(numeric, image, strict=True)]


def gate(indices, numeric, image, tolerance):
    groups = {}
    for index, numbers, visual in zip(indices, numeric, image, strict=True):
        row = pilot.RECORDS[index]
        groups.setdefault((row["seed"], row["decision"]), []).append(dict(
            candidate=row["candidate"], makespan=row["makespan"],
            numeric=max(numbers[name] for name in row["labels"]),
            image=max(visual[name] for name in row["labels"])))

    choices = []
    for (seed, decision), candidates in groups.items():
        baseline = min(candidates, key=lambda row: row["numeric"])
        shortlist = [row for row in candidates
                     if row["numeric"] <= baseline["numeric"] + tolerance]
        selected = min(shortlist, key=lambda row: (row["image"], row["numeric"]))
        best = min(candidates, key=lambda row: row["makespan"])
        choices.append(dict(seed=seed, decision=decision, selected=selected["candidate"],
                            numeric_selection=baseline["candidate"], best=best["candidate"],
                            actual_s=selected["makespan"], best_s=best["makespan"],
                            regret_s=selected["makespan"] - best["makespan"],
                            image_used=len(shortlist) > 1))
    return dict(mean_regret_s=mean(row["regret_s"] for row in choices),
                optimal_choices=sum(row["regret_s"] == 0 for row in choices),
                image_calls=sum(row["image_used"] for row in choices),
                changed_choices=sum(row["selected"] != row["numeric_selection"] for row in choices),
                choices=choices)


def compare(frames, reference):
    pilot.RECORDS[:] = loads((frames / "dataset.json").read_text(encoding="utf-8"))
    splits = {name: [i for i, row in enumerate(pilot.RECORDS) if row["seed"] in split["seeds"]]
              for name, split in reference["splits"].items()}
    train, validation, test = (splits[name] for name in ("train", "validation", "test"))
    images = np.stack([pilot.image_features(frames / row["image"]) for row in pilot.RECORDS])
    numeric_settings = reference["models"]["lightgbm"]["settings"]
    image_settings = reference["models"]["image_rbf_ridge"]["settings"]

    def predictions(indices):
        return (pilot.numeric_predict(train, indices, *numeric_settings),
                pilot.image_predict(train, indices, images, *image_settings))

    numeric_val, image_val = predictions(validation)
    weights = {i / 10: pilot.metrics(validation, blend(numeric_val, image_val, i / 10))
               for i in range(1, 10)}
    thresholds = {margin: gate(validation, numeric_val, image_val, margin)
                  for margin in (0., .25, .5, 1., 2., 4., 8., 16.)}
    weight = min(weights, key=lambda w: (weights[w]["mean_regret_s"],
                                         weights[w]["mae_s"], -w))
    threshold = min(thresholds, key=lambda t: (thresholds[t]["mean_regret_s"], t))
    numeric_test, image_test = predictions(test)
    models = {
        "lightgbm": pilot.metrics(test, numeric_test),
        "image": pilot.metrics(test, image_test),
        "weighted_average": pilot.metrics(test, blend(numeric_test, image_test, weight)),
        "close_score_gate": gate(test, numeric_test, image_test, threshold),
    }
    return dict(splits=reference["splits"], lightgbm_weight=weight, close_score_seconds=threshold,
                validation_weight_loss={w: v["mean_regret_s"] for w, v in weights.items()},
                validation_threshold_loss={t: v["mean_regret_s"] for t, v in thresholds.items()},
                models=models)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=Path, required=True)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    result = compare(args.frames, loads(args.reference.read_text(encoding="utf-8")))
    args.report.write_text(dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"LightGBM weight: {result['lightgbm_weight']}; gate: {result['close_score_seconds']} s")
    for name, row in result["models"].items():
        print(name, {key: value for key, value in row.items() if key != "choices"})


if __name__ == "__main__":
    main()
