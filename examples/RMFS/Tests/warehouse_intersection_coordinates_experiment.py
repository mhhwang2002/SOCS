"""Measure the effect of adding ordered crossing coordinates to endpoint features."""

from math import nan

from . import warehouse_image_model_experiment as pilot
from .warehouse_image_grid_experiment import compare, replay


SLOTS = 64


def intersection_coordinates(path, crossings):
    intersections = [point for point in path[1:-1] if point in crossings]
    if len(intersections) > SLOTS:
        raise ValueError(f"Route needs {len(intersections)} crossing slots, capacity is {SLOTS}.")
    coordinates = intersections + [(nan, nan)] * (SLOTS - len(intersections))
    return {f"intersection_{i}_{axis}": value
            for i, point in enumerate(coordinates, 1)
            for axis, value in zip(("x", "y"), point)}


def capture(model, epoch, selected):
    scene = pilot.capture(model, epoch, selected)
    controller = model.controller
    crossings = controller.traffic_manager.crossings
    for name, values in scene["numeric"].items():
        path = scene["paths"][name]
        x, y = scene["positions"][name]
        goal_x, goal_y = path[-1]
        values.update(endpoint_current_x=x, endpoint_current_y=y,
                      endpoint_goal_x=goal_x, endpoint_goal_y=goal_y)
        values.update(intersection_coordinates(path, crossings))
    return scene["numeric"]


def collect(job):
    return replay(job, capture)


if __name__ == "__main__":
    compare(collect, "intersection_", "intersection_lightgbm",
            dict(baseline="existing LightGBM plus endpoints", crossing_slots=SLOTS,
                 additional_features=2 * SLOTS), __doc__, baseline_prefix="endpoint_")
