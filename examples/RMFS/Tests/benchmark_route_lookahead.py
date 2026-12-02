"""Benchmark CPU/CUDA and sequential/process-parallel route trials."""

from argparse import ArgumentParser
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from json import dumps
from math import inf, isfinite
from os import environ, getpid
from pathlib import Path
from time import perf_counter

from socs.devs.TESEngin import TESEnginBase

from ..DEVSModelCreator import create_model
from .warehouse_dispatch_route_experiment import alternatives, free_flow_travel, predict_completion


def build_engine(robots, orders, *, seed=0):
    model = create_model(robot_count=robots, order_count=orders, seed=seed, full_cycle=True,
                         collision_check=True, rolling_passage="allow", crossing_stops="allow")
    engine = TESEnginBase(model, TimeIntervalAnimation=inf)
    engine.bVerbose = False
    return engine


def find_dispatch(engine):
    model = engine.model
    controller = model.controller
    start_leg = controller._start_leg
    dispatch = None

    def discover(name, goal, status, *, loaded, route=None):
        nonlocal dispatch
        if (dispatch is None and name in lowering and status == "to_rack"
                and len(route) > 1 and controller.tNow == snapshot_time):
            routes, _ = alternatives(controller, name, goal, route)
            if len(routes) > 1:
                dispatch = (name, controller.assignments[name]["order"], tuple(goal), routes)
        return start_leg(name, goal, status, loaded=loaded, route=route)

    controller._start_leg = discover
    try:
        while isfinite(model.tNext):
            snapshot_time = model.tNext
            lowering = {r.name for r in model.robots
                        if r.phase == "LowerRack" and r.tNext == snapshot_time}
            if lowering and controller.pending_orders:
                snapshot = engine.capture_snapshot()
            engine.execute_one_step()
            if dispatch is not None:
                return snapshot, dispatch
    finally:
        controller._start_leg = start_leg
    raise RuntimeError("No post-return dispatch with alternative routes.")


def bind_snapshot(snapshot, engine):
    """Rebind identity fields to an independently constructed matching model."""
    identities = {}

    def bind(saved, model):
        if saved.model_path != model.path or set(saved.children) != {c.name for c in model.children}:
            raise ValueError("Worker model does not match the captured hierarchy.")
        identities[saved.model_id] = id(model)
        return replace(saved, model_id=id(model),
                       children={c.name: bind(saved.children[c.name], c) for c in model.children})

    root = bind(snapshot.root_model, engine.model)
    return replace(snapshot, root_model=root, x_buffer=[
        (None if target is None else identities[target], value)
        for target, value in snapshot.x_buffer
    ])


def evaluate(engine, snapshot, dispatch, travel, audit_releases, label, horizon=None):
    started = perf_counter()
    engine.restore_snapshot(snapshot)
    name, order, goal, routes = dispatch
    model = engine.model
    controller = model.controller
    start_leg = controller._start_leg
    applied = False

    def inject(robot, destination, status, *, loaded, route=None):
        nonlocal applied
        if status == "to_rack" and robot == name and controller.assignments[robot]["order"] == order:
            if tuple(destination) != goal or route != routes["current"]:
                raise RuntimeError("Restored dispatch differs from the baseline.")
            applied = True
            route = routes[label]
        return start_leg(robot, destination, status, loaded=loaded, route=route)

    controller._start_leg = inject
    manager = controller.traffic_manager
    backend = manager.sweep_backend
    resident_before = dict(backend.resident_stats or {})
    intersects = backend.intersects_any
    intersects_many = backend.intersects_many
    sweep = dict(calls=0, occupied_rectangles=0, max_occupied_rectangles=0,
                 occupied_sweeps=0, candidate_rectangles=0, wall_seconds=0.,
                 batch_calls=0, batch_queries=0, batch_wall_seconds=0.)

    def timed_intersection(candidate, occupied, tolerance):
        rectangles = sweeps = 0

        def count():
            nonlocal rectangles, sweeps
            for region in occupied:
                rectangles += len(region.regions)
                sweeps += 1
                yield region

        started = perf_counter()
        result = intersects(candidate, count(), tolerance)
        sweep["wall_seconds"] += perf_counter() - started
        sweep["calls"] += 1
        sweep["candidate_rectangles"] += len(candidate.regions)
        sweep["occupied_rectangles"] += rectangles
        sweep["occupied_sweeps"] += sweeps
        sweep["max_occupied_rectangles"] = max(sweep["max_occupied_rectangles"], rectangles)
        return result

    backend.intersects_any = timed_intersection

    def timed_batch(requests, tolerance):
        started = perf_counter()
        result = intersects_many(requests, tolerance)
        sweep["batch_calls"] += 1
        sweep["batch_queries"] += len(requests)
        sweep["batch_wall_seconds"] += perf_counter() - started
        return result

    backend.intersects_many = timed_batch
    leaving, reconsider, can_start = manager.leaving, manager.reconsider, manager._can_start
    releases = {}
    release = None
    in_reconsider = False
    front = max(y for _, y in controller.rack_positions.values())

    def audit_leaving(robot, position, time):
        nonlocal release
        release = robot, Counter(), Counter()
        try:
            return leaving(robot, position, time)
        finally:
            reporter, checks, probes = release
            other_robots = len(checks) - (reporter in checks)
            region = "front" if position[1] > front else "interior"
            for group in (region, "all", *(("crossing",) if tuple(position) in manager.crossings else ())):
                row = releases.setdefault(group, dict(reports=0, robot_counts=Counter(),
                                                      checks_after=0, checks_before=0,
                                                      robots_after=0, robots_before=0))
                row["reports"] += 1
                row["robot_counts"][other_robots] += 1
                row["checks_after"] += sum(checks.values())
                row["checks_before"] += sum(probes.values())
                row["robots_after"] += len(checks)
                row["robots_before"] += len(probes)
            release = None

    def audit_reconsider(*args, **kwargs):
        nonlocal in_reconsider
        in_reconsider = True
        try:
            return reconsider(*args, **kwargs)
        finally:
            in_reconsider = False

    def audit_can_start(index):
        if release is not None:
            robot = manager.tasks[index][1]
            release[1 if in_reconsider else 2][robot] += 1
        return can_start(index)

    if audit_releases:
        manager.leaving = audit_leaving
        manager.reconsider = audit_reconsider
        manager._can_start = audit_can_start
    checked = len(controller.order_history)
    deadline = None if horizon is None else snapshot.t_now + horizon

    def score(epoch, reached):
        if not applied:
            raise RuntimeError("Candidate route was never injected.")
        scores = predict_completion(model, epoch, travel=travel)
        if resident_before:
            sweep["resident"] = {key: value - resident_before[key]
                                 for key, value in backend.resident_stats.items()}
        return {**scores, "wall_seconds": perf_counter() - started,
                "target_reached": reached, "sweep": sweep, "release_audit": releases}

    try:
        while isfinite(model.tNext):
            if deadline is not None and engine.pick_next_execution_time_type()[0] > deadline:
                return score(deadline, False)
            engine.execute_one_step()
            if model.collision_history:
                raise RuntimeError(f"Contact while evaluating {label}.")
            history = controller.order_history
            if any(event["event"] == "rack_arrival" and event["order"] == order
                   for event in history[checked:]):
                return score(engine.tNow, True)
            checked = len(history)
    finally:
        controller._start_leg = start_leg
        backend.intersects_any = intersects
        backend.intersects_many = intersects_many
        if audit_releases:
            manager.leaving, manager.reconsider, manager._can_start = leaving, reconsider, can_start
    raise RuntimeError(f"Candidate {label} did not reach its assigned rack.")


def worker_setup(snapshot, dispatch, library, robots, orders, audit_releases, batch, resident):
    global _worker
    if library:
        environ["SOCS_RMFS_CUDA_LIBRARY"] = library
    else:
        environ.pop("SOCS_RMFS_CUDA_LIBRARY", None)
    if batch:
        environ["SOCS_RMFS_CUDA_BATCH"] = "1"
    else:
        environ.pop("SOCS_RMFS_CUDA_BATCH", None)
    if resident:
        environ["SOCS_RMFS_CUDA_RESIDENT"] = "1"
    else:
        environ.pop("SOCS_RMFS_CUDA_RESIDENT", None)
    engine = build_engine(robots, orders)
    _worker = (engine, bind_snapshot(snapshot, engine), dispatch,
               free_flow_travel(engine.model.controller.roadmap.layout), audit_releases)


def worker_trial(label):
    return evaluate(*_worker, label)


def repeat_worker_trial(job):
    snapshot, dispatch, label, horizon, *sampling = job
    engine, _, _, travel, audit_releases = _worker
    if sampling:
        engine.TimeIntervalAnimation = sampling[0]
        snapshot = replace(snapshot, t_next_animation=snapshot.t_now + sampling[0])
    # Keep the model, but give each evaluation the same cold estimator cache.
    travel.cache_clear()
    row = evaluate(engine, bind_snapshot(snapshot, engine), dispatch,
                   travel, audit_releases, label, horizon)
    return label, getpid(), row


def benchmark_event_only(snapshot, dispatch, args):
    routes = tuple(dispatch[3])
    results = {}
    with ProcessPoolExecutor(
        max_workers=len(routes), initializer=worker_setup,
        initargs=(snapshot, dispatch, None, args.robots, args.orders, False, False, False),
    ) as pool:
        list(pool.map(repeat_worker_trial, ((snapshot, dispatch, label, 1., inf) for label in routes)))
        for name, interval in (("sampled_0_1s", .1), ("event_only", inf)):
            started = perf_counter()
            rows = list(pool.map(repeat_worker_trial,
                                 ((snapshot, dispatch, label, None, interval) for label in routes)))
            elapsed = perf_counter() - started
            candidates = {label: row for label, _, row in rows}
            selected = {key: min(candidates, key=lambda label: candidates[label][key])
                        for key in ("predicted_max_s", "predicted_top3_mean_s")}
            results[name] = dict(wall_seconds=elapsed, selected=selected, candidates=candidates)
            print(f"{name}: {elapsed:.3f}s, {selected}", flush=True)
    reference = results["sampled_0_1s"]["candidates"]
    actual = results["event_only"]["candidates"]
    fields = ("epoch_s", "predicted_finish_s", "predicted_max_s", "predicted_top3_mean_s")
    return results, all(actual[label][key] == reference[label][key]
                        for label in routes for key in fields)


def benchmark_worker_reuse(snapshot, dispatch, args):
    routes = tuple(dispatch[3])
    started = perf_counter()
    with ProcessPoolExecutor(
        max_workers=len(routes), initializer=worker_setup,
        initargs=(snapshot, dispatch, None, args.robots, args.orders, False, False, False),
    ) as pool:
        rounds = {}
        for index in range(3):
            labels = routes if index != 1 else routes[::-1]
            rows = list(pool.map(repeat_worker_trial,
                                 ((snapshot, dispatch, label, None) for label in labels)))
            elapsed = perf_counter() - started
            scores = {label: row for label, _, row in rows}
            pids = sorted({pid for _, pid, _ in rows})
            name = ("cold", "warm_1", "warm_2")[index]
            rounds[name] = dict(wall_seconds=elapsed, worker_pids=pids, candidates=scores)
            print(f"{name}: {elapsed:.3f}s, workers {pids}", flush=True)
            started = perf_counter()
    comparison_fields = ("epoch_s", "predicted_finish_s", "predicted_max_s", "predicted_top3_mean_s")
    for row in rounds.values():
        for label in routes:
            if any(row["candidates"][label][key] != rounds["cold"]["candidates"][label][key]
                   for key in comparison_fields):
                raise RuntimeError(f"Reused worker changed the result for {label}.")
        if row["worker_pids"] != rounds["cold"]["worker_pids"] or len(row["worker_pids"]) != len(routes):
            raise RuntimeError("The benchmark did not use the same worker for each slot across rounds.")
    rounds["cold"]["pool_shutdown_included"] = False
    return rounds


def benchmark_horizons(snapshot, dispatch, args):
    routes = tuple(dispatch[3])
    objectives = ("predicted_max_s", "predicted_top3_mean_s")
    with ProcessPoolExecutor(
        max_workers=len(routes), initializer=worker_setup,
        initargs=(snapshot, dispatch, None, args.robots, args.orders, False, False, False),
    ) as pool:
        # Warm the same pool before timing any of the alternatives.
        list(pool.map(repeat_worker_trial, ((snapshot, dispatch, label, 1.) for label in routes)))
        results = {}
        for horizon in (None, *args.horizons):
            started = perf_counter()
            rows = list(pool.map(repeat_worker_trial,
                                 ((snapshot, dispatch, label, horizon) for label in routes)))
            elapsed = perf_counter() - started
            candidates = {label: row for label, _, row in rows}
            selected = {key: min(candidates, key=lambda label: candidates[label][key])
                        for key in objectives}
            mode = "rack_arrival" if horizon is None else f"{horizon:g}s"
            results[mode] = dict(wall_seconds=elapsed, selected=selected, candidates=candidates)
            print(f"{mode}: {elapsed:.3f}s, {selected}", flush=True)
    return results


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--cuda-library", type=Path,
                        help="Also benchmark the specified CUDA library.")
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--robots", type=int, default=8)
    parser.add_argument("--orders", type=int, default=16)
    parser.add_argument("--parallel-only", action="store_true")
    parser.add_argument("--compare-event-only", action="store_true")
    parser.add_argument("--worker-reuse", action="store_true",
                        help="Time one cold and two warm CPU evaluations on a shared pool.")
    parser.add_argument("--horizons", type=float, nargs="+",
                        help="Compare fixed simulated seconds with lookahead to rack arrival.")
    parser.add_argument("--release-audit", action="store_true")
    parser.add_argument("--cuda-batch", action="store_true",
                        help="Also batch waiting robots on each sensor release.")
    parser.add_argument("--cuda-resident", action="store_true",
                        help="Also benchmark persistent GPU sweep buffers.")
    args = parser.parse_args()
    if args.horizons and (args.worker_reuse or args.cuda_library or args.cuda_batch
                          or args.cuda_resident or args.release_audit
                          or any(not isfinite(h) or h <= 0 for h in args.horizons)):
        parser.error("--horizons requires positive simulated seconds and CPU-only execution.")
    if args.worker_reuse and (args.cuda_library or args.cuda_batch or args.cuda_resident
                              or args.release_audit):
        parser.error("--worker-reuse measures CPU-only evaluation without release auditing.")
    backends = [("cpu", None, False, False)]
    if args.cuda_library is not None:
        library = str(args.cuda_library.resolve(strict=True))
        if not args.cuda_resident:
            backends.append(("cuda", library, False, False))
        if args.cuda_batch:
            backends.append(("cuda_batch", library, True, False))
        if args.cuda_resident:
            backends.append(("cuda_resident", library, True, True))
    environ.pop("SOCS_RMFS_CUDA_LIBRARY", None)
    snapshot, dispatch = find_dispatch(build_engine(args.robots, args.orders))
    name, order, goal, routes = dispatch
    print(f"Snapshot for {name}, order {order}, {len(routes)} candidates", flush=True)
    report = dict(robots=args.robots, orders=args.orders, seed=0, robot=name, order=order,
                  goal=goal, routes=routes, snapshot_time_s=snapshot.t_now)
    if args.compare_event_only:
        report["results"], report["candidate_scores_match"] = benchmark_event_only(
            snapshot, dispatch, args)
        args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
        print(f"Candidate scores match: {report['candidate_scores_match']}")
        return
    if args.worker_reuse:
        report["results"] = benchmark_worker_reuse(snapshot, dispatch, args)
        args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
        return
    if args.horizons:
        report["results"] = benchmark_horizons(snapshot, dispatch, args)
        args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")
        return
    results = {}
    expected = None
    for backend, dll, batch, resident in backends:
        for parallel in ((True,) if args.parallel_only else (False, True)):
            mode = f"{backend}_{'parallel' if parallel else 'sequential'}"
            started = perf_counter()
            worker_args = (snapshot, dispatch, dll, args.robots, args.orders,
                           args.release_audit, batch, resident)
            if parallel:
                with ProcessPoolExecutor(max_workers=len(routes), initializer=worker_setup,
                                         initargs=worker_args) as pool:
                    rows = list(pool.map(worker_trial, routes))
            else:
                worker_setup(*worker_args)
                rows = [worker_trial(label) for label in routes]
            elapsed = perf_counter() - started
            scores = {label: row for label, row in zip(routes, rows)}
            deterministic = [{key: value for key, value in row.items()
                              if key not in ("wall_seconds", "sweep", "release_audit")}
                             for row in rows]
            if expected is None:
                expected = deterministic
            elif deterministic != expected:
                raise RuntimeError(f"{mode} changed candidate arrival times or prediction scores.")
            selected = {key: min(scores, key=lambda label: scores[label][key])
                        for key in ("predicted_max_s", "predicted_top3_mean_s")}
            results[mode] = dict(wall_seconds=elapsed, selected=selected, candidates=scores)
            print(f"{mode}: {elapsed:.3f}s, {selected}", flush=True)
    report["results"] = results
    args.report.write_text(dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
