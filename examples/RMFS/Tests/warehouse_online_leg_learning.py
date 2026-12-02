"""Update a leg-delay model when the predicted bottleneck robot arrives."""

from argparse import ArgumentParser
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from itertools import pairwise
from json import dumps, loads
from math import dist, inf, isfinite
from pathlib import Path
from time import perf_counter

import numpy as np
from socs.devs.TESEngin import TESEnginBase

from ..DEVSModelCreator import create_model
from ..MotionEnergyCollector import attach_motion_collector
from .crossed_candidate_screening import route_timing
from .run_crossing_energy_comparison import DEFAULT_CONFIG, traction_work
from .run_full_workflow_energy import summarize_run
from .warehouse_dispatch_route_experiment import alternatives, free_flow_travel, predict_completion
from .warehouse_gbm_experiment import train_delay
from .warehouse_svr_experiment import fit


LEGS = ("to_rack", "to_station", "returning", "to_home")


def free_flow_energy_wh(path, loaded, config):
    _, runs, elapsed = route_timing(path, loaded=loaded)
    mass = config["robot_mass_kg"] + config["rack_mass_kg"] * loaded
    rolling = config["rolling_coefficient"] * config["gravity_m_s2"]
    wheel_work = sum(traction_work(profile, mass, rolling, profile.duration)
                     for _, _, _, profile in runs)
    return (wheel_work / config["drive_efficiency"] + config["auxiliary_power_w"] * elapsed) / 3600


def features(routes, stages, loaded, pending):
    flow = Counter(arc for path in routes.values() for arc in set(pairwise(path)))
    nodes = Counter(node for path in routes.values() for node in set(path))
    rows = {}
    for name, path in routes.items():
        arcs = set(pairwise(path))
        rows[name] = dict(
            baseline_remaining=route_timing(path, loaded=loaded[name])[2],
            loaded=loaded[name], pending_orders=pending, active_routes=len(routes),
            same_direction_m=sum(dist(*arc) * (flow[arc] - 1) for arc in arcs),
            opposite_direction_m=sum(dist(a, b) * flow[b, a] for a, b in arcs),
            shared_nodes=sum(nodes[node] > 1 for node in set(path)),
            **{f"leg_{leg}": stages[name] == leg for leg in LEGS},
        )
    return rows


def remaining_coordinates(path, position):
    """Replace the passed prefix with the physical position on the current leg."""
    if dist(position, path[-1]) < 1e-7:
        return (position,)
    for index, (start, end) in enumerate(pairwise(path)):
        if abs(dist(start, position) + dist(position, end) - dist(start, end)) < 1e-8:
            first = index + 2 if dist(position, end) < 1e-7 else index + 1
            return (position, *path[first:])
    raise ValueError(f"Robot position {position} is outside its remaining path.")


def coordinate_inputs(paths, waypoints):
    encoded = {}
    for name, path in paths.items():
        intermediate = path[1:-1]
        if len(intermediate) > waypoints:
            raise ValueError(f"{name} needs {len(intermediate)} waypoint slots, capacity is {waypoints}.")
        coordinates = (*path[0], *(value for point in intermediate for value in point),
                       *([np.nan] * (2 * (waypoints - len(intermediate)))), *path[-1])
        encoded[name] = coordinates
    return encoded


def model_inputs(rows, fields):
    base = np.array([[record["features"][key] for key in fields] for record in rows],
                    dtype=np.float32)
    if "geometry" not in rows[0]:
        return base, 0
    width = rows[0]["geometry"][1].size
    inputs = np.empty((len(rows), len(fields) + width), dtype=np.float32)
    inputs[:, :len(fields)] = base
    for i, record in enumerate(rows):
        own, positions = record["geometry"]
        coordinate_row = inputs[i, len(fields):].reshape(positions.shape)
        coordinate_row[0] = positions[own]
        coordinate_row[1:own + 1] = positions[:own]
        coordinate_row[own + 1:] = positions[own + 1:]
    return inputs, width


def simulate(seed, config, *, kind=None, offline=(), update=False, robots=4, orders=8,
             coordinate_waypoints=None, spatial_grid=False, time_overlap=False, endpoints=False,
             intersections=False, reverse_overlap=False, reverse_traffic_state=False,
             workload_score=False, energy_tolerance_s=None):
    if reverse_traffic_state:
        from .warehouse_reverse_traffic_state_experiment import traffic_features
        reverse_overlap = True
    if reverse_overlap:
        from .warehouse_reverse_overlap_experiment import FEATURE_NAMES, reverse_sections
    if intersections:
        from .warehouse_intersection_coordinates_experiment import intersection_coordinates
        endpoints = True
    if spatial_grid:
        from .warehouse_image_grid_experiment import grid_features
    if time_overlap:
        from .warehouse_time_overlap_experiment import time_overlap_features
    model = create_model(robot_count=robots, order_count=orders, seed=seed, full_cycle=True,
                         collision_check=True, rolling_passage="allow", crossing_stops="allow")
    collector = attach_motion_collector(model, model.robots, track_load=True)
    engine = TESEnginBase(model, TimeIntervalAnimation=inf)
    engine.bVerbose = False
    controller = model.controller
    travel = free_flow_travel(controller.roadmap.layout) if workload_score and kind else None
    robot_by_name = {robot.name: robot for robot in model.robots}
    robot_indices = {name: index for index, name in enumerate(sorted(robot_by_name))}
    start_leg, arrive = controller._start_leg, controller._leg_arrived
    active = {}
    awaiting = defaultdict(list)
    learned, decisions, updates = [], [], []
    duration = 0.
    coordinate_seconds = 0.
    grid_seconds = 0.
    overlap_seconds = 0.
    reverse_overlap_seconds = 0.
    endpoint_seconds = 0.
    intersection_seconds = 0.
    prediction_seconds = 0.
    workload_seconds = 0.
    energy_score_seconds = 0.
    route_coordinate_peak = 0
    estimator = None

    def retrain():
        nonlocal estimator, fields, duration
        started = perf_counter()
        samples = [*offline, *learned]
        fields = tuple(samples[0]["features"])
        if kind == "lightgbm":
            if coordinate_waypoints is None:
                estimator = train_delay(samples, fields)
            else:
                inputs, width = model_inputs(samples, fields)
                estimator = train_delay(samples, fields, inputs=inputs, coordinate_columns=width)
        else:
            estimator = fit([{"robots": samples}], fields,
                            dict(C=10., epsilon=5., gamma="scale"))
        duration += perf_counter() - started

    fields = ()
    if kind:
        retrain()

    def dispatch(name, goal, status, *, loaded, route=None):
        nonlocal coordinate_seconds, grid_seconds, overlap_seconds, endpoint_seconds
        nonlocal intersection_seconds
        nonlocal reverse_overlap_seconds
        nonlocal prediction_seconds, route_coordinate_peak
        nonlocal workload_seconds, energy_score_seconds
        baseline = controller._plan_leg(name, goal, loaded=loaded) if route is None else route
        if baseline is None:
            return False
        if len(baseline) < 2:
            return start_leg(name, goal, status, loaded=loaded, route=baseline)
        now = controller.tNow
        candidates = (alternatives(controller, name, goal, baseline, loaded=loaded)[0]
                      if kind else {"current": baseline})
        others = {other: controller.roadmap.remaining_subpath(other).coordinates()
                  for other in active if other != name}
        stages = {other: controller.robot_status[other] for other in others}
        cargo = {other: stages[other] in ("to_station", "returning") for other in others}
        stages[name], cargo[name] = status, loaded
        candidate_nodes = {node for path in candidates.values() for node in path}
        related = sorted({name, *(other for other, path in others.items()
                                  if not candidate_nodes.isdisjoint(path))})
        rows = {label: features({**others, name: path}, stages, cargo,
                                len(controller.pending_orders))
                for label, path in candidates.items()}
        if endpoints and (kind is None or len(candidates) > 1):
            started = perf_counter()
            targets = related if kind else (*others, name)
            positions = {other: robot_by_name[other].position_at(now) for other in targets}
            for label, path in candidates.items():
                for other in targets:
                    x, y = positions[other]
                    goal_x, goal_y = (path if other == name else others[other])[-1]
                    rows[label][other].update(endpoint_current_x=x, endpoint_current_y=y,
                                              endpoint_goal_x=goal_x, endpoint_goal_y=goal_y)
            endpoint_seconds += perf_counter() - started
            if intersections:
                started = perf_counter()
                crossings = controller.traffic_manager.crossings
                other_coordinates = {
                    other: intersection_coordinates(
                        remaining_coordinates(others[other], positions[other]), crossings)
                    for other in targets if other != name
                }
                for label, path in candidates.items():
                    coordinates = intersection_coordinates(
                        remaining_coordinates(path, positions[name]), crossings)
                    rows[label][name].update(coordinates)
                    for other, values in other_coordinates.items():
                        rows[label][other].update(values)
                intersection_seconds += perf_counter() - started
        if (spatial_grid or time_overlap or reverse_overlap) and (kind is None or len(candidates) > 1):
            started = perf_counter()
            positions = {other: robot.position_at(now) for other, robot in robot_by_name.items()}
            remaining = {other: remaining_coordinates(path, positions[other])
                         for other, path in others.items()}
            targets = related if kind else (*others, name)
            if time_overlap or reverse_overlap:
                vertices = {other: controller.roadmap.remaining_subpath(other).path.vertices
                            for other in others}
            for label, path in candidates.items():
                paths = {**remaining, name: remaining_coordinates(path, positions[name])}
                if spatial_grid:
                    for other, grid in grid_features(model, positions, paths, targets).items():
                        rows[label][other].update(grid)
                if time_overlap:
                    overlaps = time_overlap_features(model, paths, {**vertices, name: path}, cargo)
                    for other in targets:
                        rows[label][other].update(overlaps[other])
                if reverse_traffic_state:
                    traffic = traffic_features(model, now, paths, {**vertices, name: path}, cargo, targets)
                    for other in targets:
                        rows[label][other].update(traffic[other])
                elif reverse_overlap:
                    sections = reverse_sections(paths, {**vertices, name: path})
                    for other in targets:
                        rows[label][other].update(zip(FEATURE_NAMES, sections[other]))
            if spatial_grid:
                grid_seconds += perf_counter() - started
            if time_overlap:
                overlap_seconds += perf_counter() - started
            if reverse_overlap:
                reverse_overlap_seconds += perf_counter() - started
        geometries = {}
        if coordinate_waypoints is not None:
            started = perf_counter()
            physical_positions = {other: robot.position_at(now)
                                  for other, robot in robot_by_name.items()}
            paths = {other: remaining_coordinates(others[other], position)
                     if other in others else (position,)
                     for other, position in physical_positions.items()}
            encoded = coordinate_inputs(paths, coordinate_waypoints)
            geometry = np.array([encoded[other] for other in robot_indices], dtype=np.float32)
            route_coordinate_peak = max(route_coordinate_peak, *(len(path) for path in paths.values()))
            for label, path in candidates.items():
                proposed = remaining_coordinates(path, physical_positions[name])
                route_coordinate_peak = max(route_coordinate_peak, len(proposed))
                positions = geometry.copy()
                positions[robot_indices[name]] = coordinate_inputs(
                    {name: proposed}, coordinate_waypoints)[name]
                geometries[label] = positions
            coordinate_seconds += perf_counter() - started

        def model_row(label, robot):
            row = {"features": rows[label][robot]}
            if coordinate_waypoints is not None:
                row["geometry"] = (robot_indices[robot], geometries[label])
            return row
        selected = "current"
        watch = name
        predicted_arrival = None
        if kind and len(candidates) > 1:
            scores = {}
            bottlenecks = {}
            leg_arrivals = {}
            for label in candidates:
                targets = tuple(rows[label]) if workload_score else related
                if coordinate_waypoints is None:
                    inputs = np.array([[rows[label][other][key] for key in fields]
                                       for other in targets], dtype=float)
                else:
                    started = perf_counter()
                    inputs, _ = model_inputs([model_row(label, other) for other in targets], fields)
                    coordinate_seconds += perf_counter() - started
                started = perf_counter()
                correction = (estimator.predict(inputs, num_threads=1) if kind == "lightgbm"
                              else estimator.predict(inputs))
                prediction_seconds += perf_counter() - started
                remaining = {other: max(0., rows[label][other]["baseline_remaining"] + delay)
                             for other, delay in zip(targets, correction)}
                completion = {other: now + remaining[other] for other in related}
                bottlenecks[label] = max(related, key=completion.__getitem__)
                leg_arrivals[label] = completion[bottlenecks[label]]
                scores[label] = leg_arrivals[label]
                if workload_score:
                    started = perf_counter()
                    tail = predict_completion(model, now, travel=travel, leg_remaining=remaining,
                                              proposed_leg=(name, status, candidates[label]))
                    scores[label] = tail["predicted_max_s"]
                    workload_seconds += perf_counter() - started
            selected = min(scores, key=scores.__getitem__)
            energy_scores = {}
            if energy_tolerance_s is not None:
                started = perf_counter()
                eligible = [label for label in candidates
                            if scores[label] <= scores[selected] + energy_tolerance_s]
                if len(eligible) > 1:
                    energy_scores = {label: free_flow_energy_wh(candidates[label], loaded, config)
                                     for label in eligible}
                    selected = min(eligible, key=lambda label: (energy_scores[label], scores[label]))
                energy_score_seconds += perf_counter() - started
            watch = bottlenecks[selected]
            predicted_arrival = float(leg_arrivals[selected])
            decisions.append(dict(id=len(decisions), robot=name, stage=status, time_s=now,
                                  selected=selected, watched_robot=watch,
                                  predicted_arrival_s=predicted_arrival,
                                  eligible_energy_wh=energy_scores,
                                  training_revision=len(updates), scores={k: float(v) for k,v in scores.items()}))
            if robots > 4 and len(decisions) % 25 == 0:
                print(f"{kind} {'online' if update else 'fixed'}: {len(decisions)} decisions, "
                      f"{controller.completed_orders}/{orders} orders returned", flush=True)

        # Immutable leg identity distinguishes successive trips by one robot.
        active[name] = (name, now, status)
        if kind is None:
            for other in (*others, name):
                awaiting[active[other]].append((now, model_row(selected, other), None))
        elif update and predicted_arrival is not None:
            awaiting[active[watch]].append((now, model_row(selected, watch), decisions[-1]["id"]))
        return start_leg(name, goal, status, loaded=loaded, route=candidates[selected])

    def leg_arrived(name):
        leg = active.pop(name, None)
        records = awaiting.pop(leg, ())
        now = controller.tNow
        for epoch, row, decision in records:
            learned.append(dict(**row, actual_remaining=now - epoch))
            if decision is not None:
                updates.append(dict(decision=decision, robot=name, actual_arrival_s=now,
                                    leg_started_s=leg[1], leg=leg[2]))
        if kind and records:
            retrain()
        return arrive(name)

    controller._start_leg = dispatch
    controller._leg_arrived = leg_arrived
    started = perf_counter()
    while isfinite(model.tNext):
        engine.execute_one_step()
    stats = summarize_run(engine, collector, orders, config)
    if awaiting:
        raise RuntimeError("Run ended with pending observed leg labels.")
    return dict(**stats, contacts=len(model.collision_history), decisions=decisions,
                updates=updates, fit_seconds=duration, wall_seconds=perf_counter() - started,
                coordinate_seconds=coordinate_seconds, grid_seconds=grid_seconds,
                overlap_seconds=overlap_seconds,
                reverse_overlap_seconds=reverse_overlap_seconds,
                endpoint_seconds=endpoint_seconds,
                intersection_seconds=intersection_seconds,
                prediction_seconds=prediction_seconds,
                workload_seconds=workload_seconds,
                energy_score_seconds=energy_score_seconds,
                max_route_points=route_coordinate_peak,
                feedback_rows=learned)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--robots", type=int, default=4)
    parser.add_argument("--orders", type=int, default=8)
    parser.add_argument("--seed", type=int, default=8)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--coordinate-waypoints", type=int,
                        help="Compare LightGBM with and without raw trajectory coordinates.")
    args = parser.parse_args()
    config = loads(DEFAULT_CONFIG.read_text(encoding="utf-8-sig"))
    waypoints = args.coordinate_waypoints
    if waypoints is not None and waypoints < 0:
        parser.error("Use a nonnegative waypoint capacity.")
    training_robots, training_orders = ((args.robots, args.orders)
                                       if waypoints is not None else (4, 8))
    with ProcessPoolExecutor(max_workers=min(2, args.workers)) as pool:
        samples = [pool.submit(simulate, seed, config, robots=training_robots,
                               orders=training_orders, coordinate_waypoints=waypoints)
                   for seed in (0, 1)]
        offline = []
        for seed, future in enumerate(samples):
            rows = future.result()["feedback_rows"]
            offline.extend(rows)
            print(f"Training seed {seed}: {len(rows)} labeled rows", flush=True)
    report = dict(robots=args.robots, orders=args.orders, training_seeds=[0, 1],
                  training_robots=training_robots, training_orders=training_orders, test_seed=args.seed,
                  offline_rows=len(offline), results={})
    if waypoints is not None:
        report.update(coordinate_waypoints=waypoints, test_seeds=[args.seed, args.seed + 1])
        summary = [{key: value for key, value in row.items() if key != "geometry"} for row in offline]
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            jobs = {pool.submit(simulate, seed, config, kind="lightgbm", offline=data,
                                robots=args.robots, orders=args.orders, coordinate_waypoints=capacity):
                    f"{label}_seed_{seed}"
                    for seed in report["test_seeds"]
                    for label, data, capacity in (("summary", summary, None),
                                                   ("coordinates", offline, waypoints))}
            for future in as_completed(jobs):
                label = jobs[future]
                try:
                    row = future.result()
                except Exception as error:
                    report["results"][label] = {"error": str(error)}
                    print(f"{label}: {error}", flush=True)
                    args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
                    continue
                report["results"][label] = row
                print(label, row["makespan"], row["fleet_wh"], row["coordinate_seconds"],
                      row["prediction_seconds"], flush=True)
                args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
        args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
        if any("error" in row for row in report["results"].values()):
            raise RuntimeError("At least one coordinate comparison failed. See the report.")
        return
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        runs = {
            pool.submit(simulate, args.seed, config, kind=kind, offline=offline,
                        update=dynamic, robots=args.robots, orders=args.orders): (kind, dynamic)
            for kind in ("lightgbm", "svr") for dynamic in (False, True)
        }
        for future in as_completed(runs):
            kind, dynamic = runs[future]
            label = f"{kind}_{'online' if dynamic else 'fixed'}"
            row = future.result()
            if dynamic:
                assert row["updates"] and any(d["training_revision"] > 0 for d in row["decisions"])
                assert all(row["decisions"][u["decision"]]["watched_robot"] == u["robot"]
                           for u in row["updates"])
            report["results"][label] = row
            print(label, row["makespan"], row["fleet_wh"], len(row["updates"]), flush=True)
            args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
