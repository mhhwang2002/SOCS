"""Matched numeric and image-only models for current-leg completion."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from json import dumps, loads
from pathlib import Path
from statistics import mean
from time import perf_counter

import numpy as np

from .run_crossing_energy_comparison import DEFAULT_CONFIG
from .warehouse_online_leg_learning import LEGS, features, remaining_coordinates
from .warehouse_dispatch_route_experiment import run


SPLITS = {"train": tuple(range(20, 32)), "validation": tuple(range(32, 36)),
          "test": tuple(range(36, 40))}
COLORS = ("#1848ab", "#c63323", "#0a734f", "#925f13", "#008398",
          "#7445a6", "#30425a", "#ad1d81")


def capture(model, epoch, selected):
    controller = model.controller
    road = controller.roadmap
    positions = {robot.name: robot.position_at(epoch) for robot in model.robots}
    active = {name: phase for name, phase in controller.robot_status.items() if phase in LEGS}
    paths = {name: remaining_coordinates(road.remaining_subpath(name).coordinates(), positions[name])
             for name in active}
    cargo = {name: status in ("to_station", "returning") for name, status in active.items()}
    rows = features(paths, active, cargo, len(controller.pending_orders))
    for name, row in rows.items():
        row["is_dispatch_robot"] = int(name == selected)
    approved = {name: state["approved_path"].coordinates()
                for name, state in road.robots.items() if state["approved_path"] is not None}
    return dict(epoch=epoch, numeric=rows, active_legs=active, selected=selected,
                positions=positions, paths=paths, approved=approved,
                order_history_offset=len(controller.order_history))


def draw_scene(snapshot, edges, filename):
    from PIL import Image, ImageDraw, ImageFont

    canvas = Image.new("RGB", (512, 512), "white")
    draw = ImageDraw.Draw(canvas)
    font = ImageFont.truetype("C:/Windows/Fonts/consola.ttf", 11)
    graph = [point for edge in edges for point in edge]
    xmin, ymin = map(min, zip(*graph))
    xmax, ymax = map(max, zip(*graph))

    def point(p):
        return (16 + 480 * (p[0] - xmin) / (xmax - xmin),
                12 + 323 * (ymax - p[1]) / (ymax - ymin))

    for a, b in edges:
        draw.line((point(a), point(b)), fill="#dce2e9")
    for index, (name, position) in enumerate(sorted(snapshot["positions"].items())):
        path = snapshot["paths"].get(name, (position,))
        color = COLORS[index]
        if len(path) > 1:
            draw.line([point(p) for p in path], fill=color, width=2)
        if name in snapshot["approved"]:
            draw.line([point(p) for p in snapshot["approved"][name]], fill=color, width=4)
        x, y = point(path[-1])
        draw.ellipse((x-4, y-4, x+4, y+4), outline=color)
        x, y = point(position)
        draw.rectangle((x-3, y-3, x+3, y+3), fill=color)
        draw.text((x+4, y-10), name, fill=color, font=font)
        row = snapshot["numeric"].get(name)
        if row:
            draw.text((12, 368 + 16 * index), (
                f"{name:4} {row['baseline_remaining']:6.1f} {int(row['loaded']):4d} "
                f"{row['same_direction_m']:7.1f} {row['opposite_direction_m']:7.1f} "
                f"{row['shared_nodes']:5d} {snapshot['active_legs'][name]}"
            ), fill=color, font=font)
    sample = next(iter(snapshot["numeric"].values()))
    draw.text((12, 340), (f"Dispatch {snapshot['selected']}   Pending {sample['pending_orders']}"
                          f"   Active {sample['active_routes']}"), fill="#17233a", font=font)
    draw.text((12, 354), "Robot   Free Load  Same m   Opp m Nodes Leg", fill="#17233a", font=font)
    canvas.save(filename)


def collect(seed, folder):
    from ..WarehouseLayout import load_layout

    config = loads(DEFAULT_CONFIG.read_text(encoding="utf-8-sig"))
    layout = load_layout(home_capacity=8)
    edges = [(layout["control_points"][a], layout["control_points"][b])
             for a, neighbors in layout["adjacency"].items() for b in neighbors]
    records, skipped = [], []
    for index in (1, 4):
        try:
            trial = run(8, 16, seed, config, capture_features=capture, dispatch_index=index)
        except RuntimeError as error:
            if str(error) != f"Post-return dispatch {index} with a detour was not found.":
                raise
            skipped.append({"decision": index, "reason": str(error)})
            continue
        for label, candidate in trial["candidates"].items():
            if "error" in candidate:
                skipped.append({"decision": index, "candidate": label, "reason": candidate["error"]})
                continue
            state = candidate["dispatch_features"]
            labels = {robot: arrival - state["epoch"]
                      for robot, arrival in candidate["leg_arrivals_s"].items()}
            if set(labels) != set(state["numeric"]) or min(labels.values()) < 0.:
                raise RuntimeError("Active robots must have matching current-leg arrival labels.")
            path = folder / f"seed{seed}_dispatch{index}_{label}.png"
            draw_scene(state, edges, path)
            records.append(dict(seed=seed, decision=index, candidate=label, image=path.name,
                                features=state["numeric"], labels=labels,
                                makespan=candidate["makespan"], energy_wh=candidate["fleet_wh"]))
    print(f"Seed {seed}: {len(records)} candidate frames, {len(skipped)} exclusions", flush=True)
    return records, skipped


def image_features(path):
    from PIL import Image

    with Image.open(path) as image:
        pixels = np.asarray(image.resize((128, 128), Image.Resampling.BOX), dtype=np.float32)
    return ((255. - pixels) / 255.).reshape(-1)


def image_predict(train, test, images, alpha, scale):
    # Learn eight outputs from pixels alone. Each output uses labels only
    # for frames in which that robot has an active leg.
    x, y = images[train], images[test]

    def kernel(a, b):
        distance = np.maximum(0., (a*a).sum(axis=1)[:, None] + (b*b).sum(axis=1)
                              - 2. * (a @ b.T))
        return np.exp(-distance / scale)

    k_train, k_test = kernel(x, x), kernel(y, x)
    predictions = [dict() for _ in test]
    for name in ROBOTS:
        eligible = [i for i, index in enumerate(train) if name in RECORDS[index]["labels"]]
        targets = np.array([RECORDS[train[i]]["labels"][name] for i in eligible])
        average = targets.mean()
        system = k_train[np.ix_(eligible, eligible)] + alpha * np.eye(len(eligible))
        coefficients = np.linalg.solve(system, targets - average)
        for i, value in enumerate(average + k_test[:, eligible] @ coefficients):
            predictions[i][name] = max(0., float(value))
    return predictions


def numeric_predict(train, test, leaves, rounds):
    import lightgbm as lgb

    fields = tuple(next(iter(RECORDS[train[0]]["features"].values())))
    x, y = [], []
    for index in train:
        for name, row in RECORDS[index]["features"].items():
            x.append([row[key] for key in fields])
            y.append(RECORDS[index]["labels"][name])
    model = lgb.train(dict(objective="regression_l1", num_leaves=leaves, min_data_in_leaf=12,
                           learning_rate=.05, verbosity=-1, num_threads=1, seed=0),
                      lgb.Dataset(np.asarray(x, dtype=float), label=y), num_boost_round=rounds)
    return [{name: max(0., float(value)) for name, value in zip(RECORDS[index]["features"],
            model.predict(np.array([[row[key] for key in fields]
                                    for row in RECORDS[index]["features"].values()]), num_threads=1))}
            for index in test]


def metrics(indices, predictions):
    groups = {}
    errors = []
    for index, predictions_by_robot in zip(indices, predictions):
        row = RECORDS[index]
        targets = row["labels"]
        errors.extend(abs(predictions_by_robot[name] - value) for name, value in targets.items())
        groups.setdefault((row["seed"], row["decision"]), []).append(dict(
            candidate=row["candidate"], makespan=row["makespan"],
            predicted_max_s=max(predictions_by_robot[name] for name in targets)))
    choices = []
    for (seed, decision), group in groups.items():
        selected = min(group, key=lambda row: row["predicted_max_s"])
        best = min(group, key=lambda row: row["makespan"])
        choices.append(dict(seed=seed, decision=decision, selected=selected["candidate"],
                            best=best["candidate"], actual_s=selected["makespan"],
                            best_s=best["makespan"], regret_s=selected["makespan"]-best["makespan"]))
    return dict(mae_s=mean(errors), mean_regret_s=mean(row["regret_s"] for row in choices),
                optimal_choices=sum(row["regret_s"] == 0 for row in choices), choices=choices)


ROBOTS = tuple(f"R{i:02}" for i in range(1, 9))
RECORDS = []


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    args.frames.mkdir(parents=True, exist_ok=True)
    began = perf_counter()
    exclusions = {}
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs = {seed: pool.submit(collect, seed, args.frames) for seeds in SPLITS.values() for seed in seeds}
        for seed, job in jobs.items():
            rows, skipped = job.result()
            RECORDS.extend(rows)
            exclusions[seed] = skipped
    # A decision with a missing candidate rollout cannot provide a matched
    # selection benchmark and is removed from both models.
    invalid = {(seed, item["decision"]) for seed, rows in exclusions.items() for item in rows}
    RECORDS[:] = [row for row in RECORDS if (row["seed"], row["decision"]) not in invalid]
    train, validation, test = ([i for i, row in enumerate(RECORDS) if row["seed"] in seeds]
                               for seeds in SPLITS.values())
    images = np.stack([image_features(args.frames / row["image"]) for row in RECORDS])
    scale = float(np.median(np.sum((images[train] - images[train][0])**2, axis=1)))
    models = {}
    for name, configurations, predict in (
        ("lightgbm", tuple(product((7, 15), (40, 80))), numeric_predict),
        ("image_rbf_ridge", tuple(product((.01, .1, 1.), (scale/2, scale, scale*2))),
         lambda tr, te, alpha, width: image_predict(tr, te, images, alpha, width)),
    ):
        def rank(settings):
            report = metrics(validation, predict(train, validation, *settings))
            return report["mean_regret_s"], report["mae_s"]
        settings = min(configurations, key=rank)
        models[name] = dict(settings=settings,
                            validation=metrics(validation, predict(train, validation, *settings)),
                            test=metrics(test, predict(train, test, *settings)))
        print(name, models[name]["test"], flush=True)
    data = dict(splits={name: dict(seeds=seeds, candidates=len(indices),
                 snapshots=len({(RECORDS[i]["seed"], RECORDS[i]["decision"]) for i in indices}),
                 robot_labels=sum(len(RECORDS[i]["labels"]) for i in indices))
                 for (name, seeds), indices in zip(SPLITS.items(), (train, validation, test))},
                exclusions=exclusions, models=models, wall_seconds=perf_counter()-began)
    args.report.write_text(dumps(data, indent=2) + "\n", encoding="utf-8")
    (args.frames / "dataset.json").write_text(dumps(RECORDS, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
