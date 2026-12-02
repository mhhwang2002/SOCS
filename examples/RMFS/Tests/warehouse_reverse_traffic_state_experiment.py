"""Measure dispatch-time motion, approvals and FIFO signals at reverse overlaps."""

from itertools import pairwise
from math import dist, nan

from ..path_geometry import Subpath
from . import warehouse_image_model_experiment as pilot
from .crossed_candidate_screening import route_timing
from .warehouse_image_grid_experiment import compare, replay
from .warehouse_reverse_overlap_experiment import FEATURE_NAMES, reverse_sections


def arrival(robot, path, distance, epoch, loaded):
    if distance <= 1e-9:
        return 0.0
    _, runs, _ = route_timing(path, loaded=loaded)
    start, _, departure, profile = next(run for run in runs if distance <= run[1] + 1e-8)
    estimate = departure + profile.time_at_distance(min(profile.length, distance - start))
    state = robot._variable
    if robot.phase == "MoveTo":
        elapsed = epoch - state.start_time
        covered = state.profile.distance_at(elapsed)
        remaining = state.profile.length - covered
        # Use the live profile where it covers the first straight section.
        if distance <= min(runs[0][1], remaining) + 1e-8:
            return max(0., state.profile.time_at_distance(
                min(state.profile.length, covered + distance)) - elapsed)
    if robot.phase == "RotateTo" and state.turn_profile is not None:
        estimate += max(0., state.turn_profile.duration - (epoch - state.turn_start_time))
    return estimate


def covers_entry(approved, entry, toward):
    length = dist(entry, toward)
    step = min(1e-4, length / 2)
    point = tuple(a + (b - a) * step / length for a, b in zip(entry, toward))
    return any(abs(dist(a, point) + dist(point, b) - dist(a, b)) < 1e-8
               and dist(a, b) > 1e-9 for a, b in pairwise(approved))


def capture(model, epoch, selected):
    scene = pilot.capture(model, epoch, selected)
    paths = scene["paths"]
    road = model.controller.roadmap
    vertices = {name: road.remaining_subpath(name).path.vertices for name in paths}
    loaded = {name: row["loaded"] for name, row in scene["numeric"].items()}
    features = traffic_features(model, epoch, paths, vertices, loaded, paths)
    for name, row in scene["numeric"].items():
        row.update(features[name])
    return scene["numeric"]


def traffic_features(model, epoch, paths, vertices, loaded, targets):
    controller = model.controller
    road, manager = controller.roadmap, controller.traffic_manager
    sections = reverse_sections(paths, vertices, include_other=True)
    robots = {robot.name: robot for robot in model.robots}
    approved = {}
    for name, record in road.robots.items():
        part = record["approved_path"]
        if part is not None:
            start = max(part.start, record["released_progress"])
            approved[name] = Subpath(part.path, start, part.end).coordinates()
    order = {name: i for i, name in enumerate(manager.tuple_path.object_names)}
    queued = {}
    for i, (_, name, _) in enumerate(manager.tasks):
        if i in manager.task_wait_since and i not in manager.issued_tasks:
            queued.setdefault(name, (manager.task_wait_since[i], order[name], i))

    missing = (nan,) * 9
    keys = ("own_eta", "other_eta", "eta_gap", "own_speed", "other_speed",
            "own_entry_approved", "other_entry_approved", "own_queued", "fifo_order")
    rows = {}
    for name in targets:
        row = rows[name] = {}
        geometry, state = (nan,) * len(FEATURE_NAMES), missing
        if name in sections:
            other, geometry = sections[name]
            start, end = geometry[:2], geometry[2:4]
            own_eta = arrival(robots[name], paths[name], geometry[4], epoch, loaded[name])
            other_eta = arrival(robots[other], paths[other], geometry[5], epoch,
                                loaded[other])
            speed = []
            for robot in (robots[name], robots[other]):
                v = robot._variable
                speed.append(v.profile.velocity_at(epoch - v.start_time)
                             if robot.phase == "MoveTo" else 0.)
            fifo = (1 if queued[name] < queued[other] else -1
                    ) if name in queued and other in queued else nan
            state = (own_eta, other_eta, own_eta - other_eta, *speed,
                     int(covers_entry(approved.get(name, ()), start, end)),
                     int(covers_entry(approved.get(other, ()), end, start)),
                     int(name in queued), fifo)
        row.update(zip(FEATURE_NAMES, geometry))
        row.update({f"traffic_state_{key}": value for key, value in zip(keys, state)})
    return rows


def collect(job):
    return replay(job, capture)


if __name__ == "__main__":
    compare(collect, "traffic_state_", "traffic_state_lightgbm",
            dict(baseline="numeric plus first reverse section", lookahead=False,
                 timing="live straight motion when covered, free flow otherwise",
                 fifo="relative order of the first currently recorded unissued requests"),
            __doc__, baseline_prefix="reverse_section_")
