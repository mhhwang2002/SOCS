"""Update a leg-delay model when the predicted bottleneck robot arrives."""

from argparse import ArgumentParser
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from itertools import pairwise
from json import dumps, loads
from math import dist, isfinite
from pathlib import Path
from time import perf_counter

import numpy as np
from socs.devs.TESEngin import TESEnginBase

from ..DEVSModelCreator import create_model
from ..MotionEnergyCollector import attach_motion_collector
from .crossed_candidate_screening import route_timing
from .run_crossing_energy_comparison import DEFAULT_CONFIG
from .run_full_workflow_energy import summarize_run
from .warehouse_dispatch_route_experiment import alternatives
from .warehouse_gbm_experiment import train_delay
from .warehouse_svr_experiment import fit


LEGS = ("to_rack", "to_station", "returning", "to_home")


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


def simulate(seed, config, *, kind=None, offline=(), update=False, robots=4, orders=8):
    model = create_model(robot_count=robots, order_count=orders, seed=seed, full_cycle=True,
                         collision_check=True, rolling_passage="allow", crossing_stops="allow")
    collector = attach_motion_collector(model, model.robots, track_load=True)
    engine = TESEnginBase(model, TimeIntervalAnimation=.1)
    engine.bVerbose = False
    controller = model.controller
    start_leg, arrive = controller._start_leg, controller._leg_arrived
    active = {}
    awaiting = defaultdict(list)
    learned, decisions, updates = [], [], []
    duration = 0.
    estimator = None

    def retrain():
        nonlocal estimator, fields, duration
        started = perf_counter()
        samples = [*offline, *learned]
        fields = tuple(samples[0]["features"])
        if kind == "lightgbm":
            estimator = train_delay(samples, fields)
        else:
            estimator = fit([{"robots": samples}], fields,
                            dict(C=10., epsilon=5., gamma="scale"))
        duration += perf_counter() - started

    fields = ()
    if kind:
        retrain()

    def dispatch(name, goal, status, *, loaded, route=None):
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
        selected = "current"
        watch = name
        predicted_arrival = None
        if kind and len(candidates) > 1:
            scores = {}
            bottlenecks = {}
            for label in candidates:
                inputs = np.array([[rows[label][other][key] for key in fields]
                                   for other in related])
                correction = (estimator.predict(inputs, num_threads=1) if kind == "lightgbm"
                              else estimator.predict(inputs))
                completion = {other: now + max(0., rows[label][other]["baseline_remaining"] + delay)
                              for other, delay in zip(related, correction)}
                bottlenecks[label] = max(related, key=completion.__getitem__)
                scores[label] = completion[bottlenecks[label]]
            selected = min(scores, key=scores.__getitem__)
            watch = bottlenecks[selected]
            predicted_arrival = float(scores[selected])
            decisions.append(dict(id=len(decisions), robot=name, stage=status, time_s=now,
                                  selected=selected, watched_robot=watch,
                                  predicted_arrival_s=predicted_arrival,
                                  training_revision=len(updates), scores={k: float(v) for k,v in scores.items()}))
            if robots > 4 and len(decisions) % 25 == 0:
                print(f"{kind} {'online' if update else 'fixed'}: {len(decisions)} decisions, "
                      f"{controller.completed_orders}/{orders} orders returned", flush=True)

        # Immutable leg identity distinguishes successive trips by one robot.
        active[name] = (name, now, status)
        if kind is None:
            for other in (*others, name):
                awaiting[active[other]].append((now, rows[selected][other], None))
        elif update and predicted_arrival is not None:
            awaiting[active[watch]].append((now, rows[selected][watch], decisions[-1]["id"]))
        return start_leg(name, goal, status, loaded=loaded, route=candidates[selected])

    def leg_arrived(name):
        leg = active.pop(name, None)
        records = awaiting.pop(leg, ())
        now = controller.tNow
        for epoch, row, decision in records:
            learned.append(dict(features=row, actual_remaining=now - epoch))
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
                feedback_rows=learned)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--robots", type=int, default=4)
    parser.add_argument("--orders", type=int, default=8)
    parser.add_argument("--seed", type=int, default=8)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    config = loads(DEFAULT_CONFIG.read_text(encoding="utf-8-sig"))
    offline = [row for seed in (0, 1) for row in simulate(seed, config)["feedback_rows"]]
    report = dict(robots=args.robots, orders=args.orders, training_seeds=[0, 1],
                  training_robots=4, training_orders=8, test_seed=args.seed,
                  offline_rows=len(offline), results={})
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
