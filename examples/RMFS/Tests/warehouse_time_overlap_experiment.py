"""Compare LightGBM with and without free-flow traffic timing features."""

from collections import defaultdict
from itertools import pairwise
from math import dist

from . import warehouse_image_model_experiment as pilot
from .crossed_candidate_screening import occupancy, overlap, route_timing
from .warehouse_image_grid_experiment import compare, replay


PADDING_METERS = 0.75


def capture(model, epoch, selected):
    scene = pilot.capture(model, epoch, selected)
    paths = scene["paths"]
    vertices = {name: model.controller.roadmap.remaining_subpath(name).path.vertices
                for name in paths}
    rows = time_overlap_features(model, paths, vertices,
                                 {name: row["loaded"] for name, row in scene["numeric"].items()})
    return {name: dict(row, **rows[name]) for name, row in scene["numeric"].items()}


def time_overlap_features(model, paths, route_vertices, loaded):
    controller = model.controller
    arcs, crossings = defaultdict(list), defaultdict(list)
    scores = {name: {kind: [] for kind in ("same", "opposite", "crossing")}
              for name in paths}
    for name, points in paths.items():
        path = (points[0], *(b for a, b in pairwise(points) if dist(a, b) > 1e-9))
        if len(path) < 2:
            continue
        offsets, runs, _ = route_timing(path, loaded=loaded[name])
        vertices = route_vertices[name]
        # The physical first point can already be partway along a RoadMap arc.
        end = len(vertices) - len(path) + 1
        first = vertices[end - 1] if end > 0 and vertices[end] == path[1] else path[0]
        links = (first, *path[1:])
        for i, arc in enumerate(pairwise(links)):
            interval = occupancy(offsets, runs, i, i + 1, 0.0)
            arcs[tuple(sorted(arc))].append((name, arc, interval))
        for i, node in enumerate(path):
            if node in controller.traffic_manager.crossings:
                movement = (links[i - 1] if i else None,
                            links[i + 1] if i + 1 < len(links) else None)
                interval = occupancy(offsets, runs, i, i, PADDING_METERS)
                crossings[node].append((name, movement, interval))

    for groups, is_crossing in ((arcs, False), (crossings, True)):
        for rows in groups.values():
            for i, (name, movement, interval) in enumerate(rows):
                for other, other_movement, other_interval in rows[i + 1:]:
                    if name == other or (is_crossing and movement == other_movement):
                        continue
                    seconds = overlap(interval, other_interval)
                    if seconds > 0.0:
                        kind = ("crossing" if is_crossing else
                                "same" if movement == other_movement else "opposite")
                        scores[name][kind].append(seconds)
                        scores[other][kind].append(seconds)
    rows = {}
    for name, groups in scores.items():
        row = rows[name] = {}
        for kind, seconds in groups.items():
            row[f"overlap_{kind}_count"] = len(seconds)
            row[f"overlap_{kind}_sum_s"] = sum(seconds)
            row[f"overlap_{kind}_max_s"] = max(seconds, default=0.0)
    return rows


def collect(job):
    return replay(job, capture)


if __name__ == "__main__":
    compare(collect, "overlap_", "time_overlap_lightgbm",
            dict(crossing_padding_m=PADDING_METERS, additional_features=9,
                 timing="free flow from rest at current position"), __doc__)
