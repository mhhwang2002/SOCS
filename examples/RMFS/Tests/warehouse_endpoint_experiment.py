"""Compare matched LightGBM models with and without current-leg endpoints."""

from . import warehouse_image_model_experiment as pilot
from .warehouse_image_grid_experiment import compare, replay


def capture(model, epoch, selected):
    scene = pilot.capture(model, epoch, selected)
    for name, row in scene["numeric"].items():
        x, y = scene["positions"][name]
        goal_x, goal_y = scene["paths"][name][-1]
        row.update(endpoint_current_x=x, endpoint_current_y=y,
                   endpoint_goal_x=goal_x, endpoint_goal_y=goal_y)
    return scene["numeric"]


def collect(job):
    return replay(job, capture)


if __name__ == "__main__":
    compare(collect, "endpoint_", "endpoint_lightgbm",
            dict(additional_features=4, source="dispatch-time position and current-leg goal"), __doc__)
