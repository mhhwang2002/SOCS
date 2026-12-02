"""Compare LightGBM with and without the first reverse-direction shared section."""

from collections import defaultdict
from itertools import pairwise
from math import dist, nan

from . import warehouse_image_model_experiment as pilot
from .warehouse_image_grid_experiment import compare, replay


FIELDS = ("start_x", "start_y", "end_x", "end_y", "own_distance", "other_distance")
FEATURE_NAMES = tuple(f"reverse_section_{field}" for field in FIELDS)


def reverse_sections(paths, vertices, *, include_other=False):
    arcs = defaultdict(list)
    for name, path in paths.items():
        if len(path) < 2:
            continue
        # Identify the RoadMap arc even when the physical position is mid-arc.
        full = vertices[name]
        next_index = len(full) - len(path) + 1
        links = (full[next_index - 1], *path[1:])
        distance = 0.0
        for index, ((a, b), (start, end)) in enumerate(zip(pairwise(links), pairwise(path))):
            length = dist(start, end)
            if length > 1e-9:
                arcs[a, b].append((name, index, start, distance))
            distance += length

    sections = defaultdict(list)
    for (a, b), rows in arcs.items():
        length = dist(a, b)
        for name, index, start, distance in rows:
            for other, other_index, other_start, other_distance in arcs.get((b, a), ()):
                if name == other:
                    continue
                start_offset = dist(a, start)
                end_offset = length - dist(b, other_start)
                if end_offset - start_offset <= 1e-9:
                    continue
                end = tuple(x + (y - x) * end_offset / length for x, y in zip(a, b))
                sections[name, other].append((index, other_index, start, end, distance,
                                              other_distance))

    nearest = {}
    for (name, other), matches in sections.items():
        by_arc = {(row[0], row[1]): row for row in matches}
        for index, other_index, start, end, distance, other_distance in matches:
            while (index + 1, other_index - 1) in by_arc:
                next_row = by_arc[index + 1, other_index - 1]
                if dist(end, next_row[2]) > 1e-9:
                    break
                index, other_index, _, end, _, other_distance = next_row
            key = distance, other_distance, other
            if name not in nearest or key < nearest[name][0]:
                nearest[name] = key, (*start, *end, distance, other_distance)
    if include_other:
        return {name: (key[2], values) for name, (key, values) in nearest.items()}
    return {name: nearest[name][1] if name in nearest else (nan,) * len(FIELDS)
            for name in paths}


def capture(model, epoch, selected):
    scene = pilot.capture(model, epoch, selected)
    paths = scene["paths"]
    road = model.controller.roadmap
    vertices = {name: road.remaining_subpath(name).path.vertices for name in paths}
    for name, values in reverse_sections(paths, vertices).items():
        scene["numeric"][name].update(zip(FEATURE_NAMES, values))
    return scene["numeric"]


def collect(job):
    return replay(job, capture)


if __name__ == "__main__":
    compare(collect, "reverse_section_", "reverse_section_lightgbm",
            dict(additional_features=FIELDS, tie_break="own distance, other distance, other robot ID",
                 geometry="continuous shared reverse arcs, based on physical remaining paths"),
            __doc__)
