"""Features and LightGBM inference for individual RMFS travel legs."""

from functools import lru_cache
from itertools import pairwise
from math import atan2, degrees, dist, isfinite
from pathlib import Path

from .motion import StraightProfile

MODEL_PATH = Path(__file__).with_name('precomputed') / 'arrival_time.txt'
FEATURES = ('free_flow_s', 'length_m', 'turns', 'loaded', 'fleet_size',
            'moving_robots', 'same_direction_m', 'opposite_direction_m', 'shared_vertices')


def arrival_features(controller, name, route, loaded):
    planner = controller.path_planner
    profile = planner.graph['profiles']['loaded' if loaded else 'empty']
    heading = controller.roadmap.robots[name].get('heading_deg')
    length = run = elapsed = 0.
    turns = 0
    arcs = set(pairwise(route))
    vertices = set(route[1:])
    for a, b in pairwise(route):
        step = dist(a, b)
        direction = degrees(atan2(b[1] - a[1], b[0] - a[0]))
        turn = 0. if heading is None else abs((direction - heading + 180.) % 360. - 180.)
        if turn > 1e-6:
            if run:
                elapsed += StraightProfile(run, profile['acceleration'], profile['deceleration'],
                                           profile['speed']).duration
                run = 0.
            elapsed += turn / profile['yaw_rate']
            turns += 1
        heading = direction
        length += step
        run += step
    if run:
        elapsed += StraightProfile(run, profile['acceleration'], profile['deceleration'],
                                   profile['speed']).duration
    moving = same = opposite = shared = 0
    for other in controller.roadmap.paths:
        if other == name:
            continue
        points = controller.roadmap.remaining_subpath(other).coordinates()
        if len(points) < 2:
            continue
        moving += 1
        shared += len(vertices.intersection(points))
        for a, b in pairwise(points):
            if (a, b) in arcs:
                same += dist(a, b)
            if (b, a) in arcs:
                opposite += dist(a, b)
    return elapsed, length, turns, int(loaded), len(controller.robot_status), moving, same, opposite, shared


@lru_cache(maxsize=1)
def load_arrival_predictor():
    try:
        from lightgbm import Booster
    except ImportError as exc:
        raise ValueError('Expected arrival time requires the LightGBM dependency.') from exc
    if not MODEL_PATH.is_file():
        raise ValueError('The trained RMFS arrival model is missing.')
    booster = Booster(model_file=str(MODEL_PATH))
    if tuple(booster.feature_name()) != FEATURES:
        raise ValueError('The trained RMFS arrival model uses an incompatible feature schema.')

    def predict(controller, name, route, loaded):
        features = arrival_features(controller, name, route, loaded)
        if not features[1]:
            return 0.
        delay = float(booster.predict([features], num_threads=1)[0])
        if not isfinite(delay):
            raise ValueError('The RMFS arrival model produced an invalid prediction.')
        return max(0., features[0] + delay)

    return predict
