"""Compare baseline LightGBM with local raster occupancy features."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from json import dumps, loads
from pathlib import Path
from time import perf_counter

import numpy as np
from PIL import Image, ImageDraw

from ..path_geometry import Subpath
from . import warehouse_image_model_experiment as pilot


CELLS = 3
CELL_METERS = 3
PIXELS_PER_METER = 12
MARK_WIDTH_METERS = 1.5


def occupancy(items, center):
    cell_pixels = CELL_METERS * PIXELS_PER_METER
    size = CELLS * cell_pixels
    width = round(MARK_WIDTH_METERS * PIXELS_PER_METER)
    half = width / 2
    raster = Image.new("L", (size, size))
    draw = ImageDraw.Draw(raster)
    for path in items:
        pixels = [(round(size / 2 + (x - center[0]) * PIXELS_PER_METER),
                   round(size / 2 - (y - center[1]) * PIXELS_PER_METER)) for x, y in path]
        if len(pixels) > 1:
            draw.line(pixels, fill=1, width=width)
        for x, y in pixels:
            draw.rectangle((x - half, y - half, x + half - 1, y + half - 1), fill=1)
    return np.asarray(raster).reshape(CELLS, cell_pixels, CELLS, cell_pixels).mean(axis=(1, 3))


def capture(model, epoch, selected):
    scene = pilot.capture(model, epoch, selected)
    grids = grid_features(model, scene["positions"], scene["paths"], scene["paths"])
    for name, row in scene["numeric"].items():
        row.update(grids[name])
    return scene["numeric"]


def grid_features(model, positions, paths, targets):
    manager = model.controller.traffic_manager
    approved = {}
    for name, record in model.controller.roadmap.robots.items():
        part = record["approved_path"]
        if part is not None:
            start = max(part.start, record["released_progress"])
            approved[name] = Subpath(part.path, start, part.end).coordinates()
    channels = {
        "position": {name: (point,) for name, point in positions.items()},
        "remaining": paths,
        "approved": approved,
    }
    rows = {}
    for name in targets:
        path = paths[name]
        crossing = next((point for point in path[1:] if tuple(point) in manager.crossings), None)
        center = crossing if crossing is not None else path[-1]
        grid = {"grid_has_crossing": int(crossing is not None)}
        for channel, tracks in channels.items():
            cells = occupancy((track for other, track in tracks.items() if other != name), center)
            grid.update({f"grid_{channel}_{row}_{col}": float(cells[row, col])
                         for row, col in product(range(CELLS), repeat=2)})
        rows[name] = grid
    return rows


def replay(job, capture_features):
    seed, decision, labels = job
    config = loads(pilot.DEFAULT_CONFIG.read_text(encoding="utf-8-sig"))
    trial = pilot.run(8, 16, seed, config, capture_features=capture_features,
                      dispatch_index=decision, capture_only=True)
    if set(trial["candidates"]) != set(labels):
        raise RuntimeError(f"Replay changed candidates for seed {seed}, dispatch {decision}.")
    return {label: row["dispatch_features"] for label, row in trial["candidates"].items()}


def collect(job):
    return replay(job, capture)


def evaluate(records):
    pilot.RECORDS[:] = records
    train, validation, test = ([i for i, row in enumerate(records) if row["seed"] in seeds]
                               for seeds in pilot.SPLITS.values())
    scores = {}
    for settings in product((7, 15), (40, 80)):
        scores[settings] = pilot.metrics(validation, pilot.numeric_predict(train, validation, *settings))
    chosen = min(scores, key=lambda settings: (scores[settings]["mean_regret_s"], scores[settings]["mae_s"]))
    return dict(settings=chosen, validation=scores[chosen],
                test=pilot.metrics(test, pilot.numeric_predict(train, test, *chosen)))


def compare(collector, prefix, model_name, metadata, description, *, baseline_prefix=None):
    parser = ArgumentParser(description=description)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    began = perf_counter()
    records = loads(args.dataset.read_text(encoding="utf-8"))
    groups = {}
    for row in records:
        groups.setdefault((row["seed"], row["decision"]), []).append(row["candidate"])
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        replays = dict(zip(groups, pool.map(collector, [(seed, decision, labels)
                            for (seed, decision), labels in groups.items()])))
    baseline, augmented = [], []
    new_prefixes = (prefix, baseline_prefix) if baseline_prefix is not None else (prefix,)
    for row in records:
        key = row["seed"], row["decision"]
        features = replays[key][row["candidate"]]
        original = {name: {k: v for k, v in values.items() if not k.startswith(new_prefixes)}
                    for name, values in features.items()}
        if row["features"] != original:
            raise RuntimeError(f"Replay changed archived numeric features for {key}, {row['candidate']}.")
        baseline.append(dict(row, features={
            name: {k: v for k, v in values.items() if not k.startswith(prefix)}
            for name, values in features.items()
        }))
        augmented.append(dict(row, features=features))
    report = dict(
        robot_count=8, order_count=16, dispatch_snapshots=len(groups), candidates=len(records),
        splits=pilot.SPLITS,
        metadata=metadata, baseline=evaluate(baseline), **{model_name: evaluate(augmented)},
        wall_seconds=perf_counter() - began,
    )
    args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
    for name in ("baseline", model_name):
        print(name, {k: v for k, v in report[name]["test"].items() if k != "choices"})


def main():
    compare(collect, "grid_", "grid_lightgbm",
            dict(cells_per_side=CELLS, cell_meters=CELL_METERS, pixels_per_meter=PIXELS_PER_METER,
                 mark_width_meters=MARK_WIDTH_METERS, extra_features=3 * CELLS ** 2 + 1), __doc__)


if __name__ == "__main__":
    main()
