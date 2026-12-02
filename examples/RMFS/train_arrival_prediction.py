"""Train the dispatch ETA model from simulated rack and workstation arrivals."""

from argparse import ArgumentParser
from math import isfinite
from statistics import mean

from .arrival_prediction import FEATURES, MODEL_PATH, arrival_features
from .DEVSModelCreator import create_model, workflow_engine_factory


def collect(robots, orders, seed, layout, motion_graph):
    model = create_model(robot_count=robots, order_count=orders, seed=seed, layout=layout,
                         motion_graph=motion_graph, full_cycle=True,
                         rolling_passage='allow', crossing_stops='allow')
    controller = model.controller
    start_leg, arrive = controller._start_leg, controller._leg_arrived
    active, samples = {}, []

    def start(name, goal, status, *, loaded, route=None):
        if status in ('to_rack', 'to_station'):
            route = controller._plan_leg(name, goal, loaded=loaded) if route is None else route
            if route is None:
                return False
            if len(route) > 1:
                active[name] = (controller.tNow, arrival_features(controller, name, route, loaded))
        return start_leg(name, goal, status, loaded=loaded, route=route)

    def finish(name):
        sample = active.pop(name, None)
        if sample is not None:
            started, features = sample
            samples.append((features, controller.tNow - started))
        return arrive(name)

    controller._start_leg, controller._leg_arrived = start, finish
    engine = workflow_engine_factory()(model)
    engine.bVerbose = False
    while isfinite(model.tNext):
        engine.execute_one_step()
    if controller.completed_orders != orders:
        raise RuntimeError(f'Training run {seed} did not complete all orders.')
    return samples


def main():
    import lightgbm as lgb
    import numpy as np
    from web.rmfs.server import LIVE_LAYOUT, motion_graph, warehouse

    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', type=int, default=6)
    args = parser.parse_args()
    if args.seeds < 3:
        parser.error('Use at least two training seeds and one held-out seed.')
    layout, graph = warehouse(LIVE_LAYOUT), motion_graph(LIVE_LAYOUT)
    training, held_out = [], []
    for seed in range(args.seeds):
        for robots in (2, 6, 12):
            samples = collect(robots, 2 * robots, seed, layout, graph)
            (held_out if seed == args.seeds - 1 else training).extend(samples)
        print(f'Collected seed {seed}', flush=True)
    x = np.array([features for features, _ in training])
    delay = [actual - features[0] for features, actual in training]
    model = lgb.train(dict(objective='regression_l1', min_data_in_leaf=8, num_leaves=7,
                           num_threads=1, verbosity=-1, seed=0),
                      lgb.Dataset(x, label=delay, feature_name=list(FEATURES)), num_boost_round=35)
    model.save_model(str(MODEL_PATH))
    print(f'{len(training)} training legs, {len(held_out)} held-out legs.')
    for loaded in (False, True):
        samples = [(features, actual) for features, actual in held_out if features[3] == loaded]
        estimates = model.predict([features for features, _ in samples], num_threads=1)
        baseline = mean(abs(features[0] - actual) for features, actual in samples)
        mae = mean(abs(max(0., features[0] + delay) - actual)
                   for (features, actual), delay in zip(samples, estimates))
        print(f'{"Loaded" if loaded else "Unloaded"} ({len(samples)} legs): '
              f'MAE free flow {baseline:.2f}s, LightGBM {mae:.2f}s.')


if __name__ == '__main__':
    main()
