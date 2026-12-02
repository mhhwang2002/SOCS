"""Compare recorded image judgments and LightGBM against full DEVS rollouts."""

from argparse import ArgumentParser
from json import dumps, loads
from pathlib import Path


SEEDS = (10, 11, 12)


def write(path, data):
    path.write_text(dumps(data, indent=2) + "\n", encoding="utf-8")


def prepare(folder):
    from .benchmark_route_lookahead import build_engine, find_dispatch
    from .warehouse_gbm_experiment import capture

    for seed in SEEDS:
        engine = build_engine(8, 16, seed=seed)
        snapshot, (name, order, goal, routes) = find_dispatch(engine)
        model = engine.model
        controller = model.controller
        roadmap = controller.roadmap
        start_leg = controller._start_leg
        images, inputs = {}, {}
        for label, route in routes.items():
            engine.restore_snapshot(snapshot)
            applied = False

            def inject(robot, destination, status, *, loaded, route=None):
                nonlocal applied
                if status == "to_rack" and robot == name and controller.assignments[robot]["order"] == order:
                    applied = True
                    route = routes[label]
                return start_leg(robot, destination, status, loaded=loaded, route=route)

            controller._start_leg = inject
            try:
                while not applied:
                    engine.execute_one_step()
            finally:
                controller._start_leg = start_leg
            epoch = engine.tNow
            inputs[label] = capture(model, epoch, name)["robots"]
            robots = {}
            for robot in model.robots:
                n = robot.name
                approved = roadmap.robots[n]["approved_path"]
                robots[n] = dict(position=robot.position_at(epoch),
                                 route=roadmap.remaining_subpath(n).coordinates(),
                                 approved=None if approved is None else approved.coordinates(),
                                 state=controller.robot_status[n])
            images[label] = robots
        layout = roadmap.layout
        edges = [(layout["control_points"][a], layout["control_points"][b])
                 for a, neighbours in layout["adjacency"].items() for b in neighbours]
        write(folder / f"seed_{seed}_state.json", dict(seed=seed, robot=name, order=order,
              goal=goal, epoch=epoch, edges=edges, routes=routes,
              stations=list(controller.workstations.values()), candidates=images))
        write(folder / f"seed_{seed}_inputs.json", inputs)


def render(folder):
    from PIL import Image, ImageDraw, ImageFont

    font_root = Path("C:/Windows/Fonts")
    title = ImageFont.truetype(str(font_root / "segoeuib.ttf"), 17)
    small = ImageFont.truetype(str(font_root / "segoeui.ttf"), 13)
    palette = ("#2354ab", "#d54324", "#168453", "#aa7116", "#037b92",
               "#7856a0", "#465163", "#845638")
    for seed in SEEDS:
        data = loads((folder / f"seed_{seed}_state.json").read_text(encoding="utf-8"))
        candidates = data["candidates"]
        all_points = [point for edge in data["edges"] for point in edge]
        xmin, ymin = map(min, zip(*all_points))
        xmax, ymax = map(max, zip(*all_points))
        width, height = 580, 350
        canvas = Image.new("RGB", (2 * width, 43 + height * ((len(candidates) + 1) // 2)), "white")
        draw = ImageDraw.Draw(canvas)
        draw.text((12, 6), f"Seed {seed}   |   {data['robot']} redeploys at {data['epoch']:.1f} s",
                  font=title, fill="#18263b")
        draw.text((12, 26), "Magenta = candidate robot. Square = current position. Circle = destination. Dark stroke = approved segment.",
                  font=small, fill="#18263b")
        for index, (label, robots) in enumerate(candidates.items()):
            x0, y0 = index % 2 * width, 43 + index // 2 * height
            sx, sy = (width - 55) / (xmax - xmin), (height - 52) / (ymax - ymin)

            def point(p):
                return (x0 + 18 + (p[0] - xmin) * sx, y0 + 30 + (ymax - p[1]) * sy)

            draw.text((x0 + 12, y0 + 4), label, font=title, fill="#18263b")
            for a, b in data["edges"]:
                draw.line([point(a), point(b)], fill="#dce2e9")
            for station in data["stations"]:
                x, y = point(station)
                draw.rectangle((x-2, y-2, x+2, y+2), fill="#95a1ad")
            colors = {name: "#c11681" if name == data["robot"] else palette[i]
                      for i, name in enumerate(sorted(robots))}
            for name in sorted(robots, key=lambda n: n == data["robot"]):
                robot, color = robots[name], colors[name]
                path = [point(p) for p in robot["route"]]
                if len(path) > 1:
                    draw.line(path, fill=color, width=3 if name == data["robot"] else 2)
                if robot["approved"]:
                    draw.line([point(p) for p in robot["approved"]], fill=color, width=6)
                x, y = path[-1]
                draw.ellipse((x-5, y-5, x+5, y+5), outline=color, width=2)
            for name, robot in robots.items():
                x, y = point(robot["position"])
                color = colors[name]
                draw.rectangle((x-4, y-4, x+4, y+4), fill=color, outline="white")
                draw.text((x+5, y-13), name, font=small, fill=color, stroke_width=1, stroke_fill="white")
        canvas.save(folder / f"seed_{seed}.png")


def compare(folder, training, judgments, report):
    from concurrent.futures import ProcessPoolExecutor

    import numpy as np
    from .run_crossing_energy_comparison import DEFAULT_CONFIG
    from .warehouse_dispatch_route_experiment import run
    from .warehouse_gbm_experiment import train_delay

    dataset = loads(training.read_text(encoding="utf-8"))
    predictions = loads(judgments.read_text(encoding="utf-8"))
    samples = [robot for row in dataset["data"] if row["seed"] in dataset["training_seeds"]
               for robot in row["robots"]]
    fields = tuple(samples[0]["features"])
    estimator = train_delay(samples, fields)
    config = loads(DEFAULT_CONFIG.read_text(encoding="utf-8-sig"))
    results = {}
    with ProcessPoolExecutor(max_workers=len(SEEDS)) as pool:
        jobs = {seed: pool.submit(run, 8, 16, seed, config) for seed in SEEDS}
        for seed, job in jobs.items():
            state = loads((folder / f"seed_{seed}_state.json").read_text(encoding="utf-8"))
            inputs = loads((folder / f"seed_{seed}_inputs.json").read_text(encoding="utf-8"))
            truth = job.result()
            assert (truth["dispatch"]["order"], truth["dispatch"]["time"]) == (state["order"], state["epoch"])
            scores, outcomes = {}, {}
            for label, candidate in truth["candidates"].items():
                if "error" in candidate:
                    outcomes[label] = {"failure": candidate["error"]}
                else:
                    outcomes[label] = {key: candidate[key] for key in ("makespan", "fleet_wh", "rack_arrival_s")}
                assert list(map(list, candidate["route"])) == state["routes"][label]
                rows = tuple(inputs[label].values())
                correction = estimator.predict(np.array([[row[key] for key in fields] for row in rows]),
                                               num_threads=1)
                scores[label] = float(max(np.maximum(0., correction + np.array(
                    [row["baseline_remaining"] for row in rows]))))
            chosen = dict(image=predictions[str(seed)]["candidate"],
                          lightgbm=min(scores, key=scores.__getitem__))
            best = min((label for label in outcomes if "failure" not in outcomes[label]),
                       key=lambda label: outcomes[label]["makespan"])
            results[str(seed)] = dict(selected=chosen, best=best, lightgbm_scores_s=scores,
                                      outcomes=outcomes, image_judgment=predictions[str(seed)])
    write(report, dict(robots=8, orders=16, training_seeds=dataset["training_seeds"], trials=results))
    print(dumps(results, indent=2))


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("prepare", "render", "compare"))
    parser.add_argument("folder", type=Path)
    parser.add_argument("--training", type=Path)
    parser.add_argument("--judgments", type=Path)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    args.folder.mkdir(parents=True, exist_ok=True)
    if args.stage == "prepare":
        prepare(args.folder)
    elif args.stage == "render":
        render(args.folder)
    elif args.training and args.judgments and args.report:
        compare(args.folder, args.training, args.judgments, args.report)
    else:
        parser.error("compare requires --training, --judgments, and --report")


if __name__ == "__main__":
    main()
