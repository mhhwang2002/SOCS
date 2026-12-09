"""Serve the RMFS demo and stream events from the existing SOCS engine."""

import json
import logging
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from functools import lru_cache
from math import atan2, isfinite, radians
from pathlib import Path
from threading import BoundedSemaphore
from time import monotonic
from urllib.parse import parse_qs, urlsplit

from examples.RMFS.DEVSModelCreator import create_model, workflow_engine_factory
from examples.RMFS.WarehouseLayout import load_layout
from examples.RMFS.motion_graph import compile_motion_graph, load_motion_graph
from examples.RMFS.motion import EMPTY, LOADED, Limits
from examples.RMFS.planar_geometry import sweep_2d

from .energy import FleetEnergy


PUBLIC = Path(__file__).with_name('public')
CACHE = Path(__file__).resolve().parents[2] / 'examples/RMFS/precomputed/warehouse30_motion_graph.json'
RUN_SLOT = BoundedSemaphore(1)
MAX_RUN_SECONDS = 1500
LIVE_LAYOUT = 'south-expansion'
DEFAULT_LAYOUT_SETTINGS = (12, 2)


@lru_cache(maxsize=2)
def warehouse(layout_name='original', layout_settings=DEFAULT_LAYOUT_SETTINGS):
    workdesks, buffer_lines = layout_settings
    return load_layout(home_capacity=30, south_expansion=layout_name == 'south-expansion',
                       workdesks=workdesks, buffer_lines=buffer_lines)


@lru_cache(maxsize=2)
def motion_graph(layout_name='original', drive_profiles=None, layout_settings=DEFAULT_LAYOUT_SETTINGS):
    layout = warehouse(layout_name, layout_settings)
    if drive_profiles is not None:
        return compile_motion_graph(layout, dict(zip(('empty', 'loaded'), drive_profiles, strict=True)))
    if layout_name == 'south-expansion':
        return compile_motion_graph(layout)
    return load_motion_graph(CACHE, layout=layout)


def layout_payload(layout_name='original', layout_settings=DEFAULT_LAYOUT_SETTINGS):
    layout = warehouse(layout_name, layout_settings)
    return dict(segments=layout['segments'], stations=layout['warehouse_stations'],
                homes=layout['warehouse_homes'],
                racks=[(str(key), value) for key, value in layout['warehouse_racks'].items()])


def robot_specs(data):
    bounds = dict(acceleration=(.01, 5), deceleration=(.01, 5), speed=(.05, 5),
                  yaw_acceleration=(1, 720), yaw_deceleration=(1, 720), yaw_speed=(1, 180))
    keys = {'rack_mass', *(f'{mode}_{parameter}' for mode in ('unloaded', 'loaded') for parameter in bounds)}
    if not isinstance(data, dict) or set(data) - {'robot_mass'} != keys:
        raise ValueError('Provide all RMFS robot specifications.')

    def bounded(key, limits):
        value = data[key]
        if type(value) not in (float, int) or not limits[0] <= value <= limits[1]:
            raise ValueError(f'Check the value for {key.replace("_", " ")}.')
        return value

    drive, turn = [], []
    calibrated = (55.9125, 32.4505)
    for mode, base, rate in zip(('unloaded', 'loaded'), (EMPTY, LOADED), calibrated, strict=True):
        acceleration, deceleration, speed, yaw_acceleration, yaw_deceleration, yaw_speed = (
            bounded(f'{mode}_{name}', limits) for name, limits in bounds.items())
        drive.append(Limits(acceleration, deceleration, base.yaw_rate if yaw_speed == rate else yaw_speed, speed))
        turn.append(tuple(map(radians, (yaw_acceleration, yaw_deceleration, yaw_speed))))
    default_turn = tuple(tuple(map(radians, (143.2394, 143.2394, rate))) for rate in calibrated)
    return dict(drive_profiles=None if tuple(drive) == (EMPTY, LOADED) else tuple(drive),
                turn_profiles=None if tuple(turn) == default_turn else tuple(turn),
                rack_mass=bounded('rack_mass', (0, 2000)),
                robot_mass=bounded('robot_mass', (1, 2000)) if 'robot_mass' in data else None)


def parse_layout_settings(data):
    if not isinstance(data, dict) or set(data) != {'workdesks', 'buffer_lines'}:
        raise ValueError('Specify workdesks and buffer lines per side.')
    workdesks, buffer_lines = data['workdesks'], data['buffer_lines']
    if type(workdesks) is not int or not 1 <= workdesks <= 12:
        raise ValueError('Workdesks per side must be a whole number from 1 to 12.')
    if type(buffer_lines) is not int or not 0 <= buffer_lines <= 4:
        raise ValueError('Buffer lines per side must be a whole number from 0 to 4.')
    return workdesks, buffer_lines


def options(data):
    if not isinstance(data, dict) or set(data) - {'specs', 'arrivals', 'dispatch', 'layout'} != {'robots', 'orders', 'animation'}:
        raise ValueError('Specify the robot count, order count, and animation setting.')
    robots, orders, animation = (data[key] for key in ('robots', 'orders', 'animation'))
    layout_settings = parse_layout_settings(data['layout']) if 'layout' in data else DEFAULT_LAYOUT_SETTINGS
    capacity = len(warehouse(LIVE_LAYOUT, layout_settings)['warehouse_homes'])
    if type(robots) is not int or not 1 <= robots <= capacity:
        raise ValueError(f'Robot count must be a whole number from 1 to {capacity}.')
    if type(orders) is not int or not 1 <= orders <= 100:
        raise ValueError('Order count must be a whole number from 1 to 100.')
    if type(animation) is not bool:
        raise ValueError('The animation setting must be true or false.')
    settings = robot_specs(data['specs']) if 'specs' in data else {}
    settings['layout_settings'] = layout_settings
    if 'arrivals' in data:
        from examples.RMFS.OrderGenerator import OrderGenerator

        arrivals = data['arrivals']
        if not isinstance(arrivals, dict) or set(arrivals) - {
                'initial_orders', 'arrival_pattern', 'arrival_interval', 'arrival_seed'}:
            raise ValueError('Check your order arrival settings.')
        OrderGenerator(orders, **arrivals)
        settings['arrivals'] = arrivals
    if 'dispatch' in data:
        dispatch = data['dispatch']
        if (not isinstance(dispatch, dict)
                or set(dispatch) != {'candidate_racks', 'rack_matching', 'station_matching', 'criterion'}
                or type(dispatch['candidate_racks']) is not int or dispatch['candidate_racks'] not in (1, 2)
                or any(dispatch[k] not in ('single', 'multiple') for k in ('rack_matching', 'station_matching'))
                or dispatch['criterion'] not in ('fifo', 'random', 'distance', 'eta')):
            raise ValueError('Check your dispatch settings.')
        settings['dispatch'] = dispatch
        if dispatch['criterion'] == 'eta':
            from examples.RMFS.arrival_prediction import load_arrival_predictor

            settings['arrival_predictor'] = load_arrival_predictor()
    return robots, orders, animation, settings


def observe(robot, edge_ids, pending, phase_started):
    apply_edge = robot._apply_edge

    def record(edge, event):
        apply_edge(edge, event)
        if edge.src != edge.dst:
            phase_started[robot.name] = robot.tNow
        pending.append([robot.tNow, robot.name, edge_ids[edge]])

    robot._apply_edge = record


def sweep_updates(roadmap, previous, time):
    for name, path in roadmap.paths.items():
        record = roadmap.robots[name]
        approved = record['approved_path']
        progress = record['released_progress']
        end = approved.end if approved is not None and progress < approved.end else None
        state = (path, progress, end)
        if previous.get(name) == state:
            continue
        previous[name] = state

        def boxes(part):
            return sweep_2d(part, roadmap.footprints[name], roadmap.policy).rectangles_2d[1]

        remaining = boxes(roadmap.remaining_subpath(name))
        authorized = boxes(roadmap.remaining_subpath(name, end)) if end is not None else ()
        yield [time, name, remaining, authorized]


def simulate(robots, orders, animation, emit, *, layout_name='original',
             drive_profiles=None, turn_profiles=None, rack_mass=None, robot_mass=None,
             arrivals=None, dispatch=None, arrival_predictor=None, layout_settings=DEFAULT_LAYOUT_SETTINGS):
    started = monotonic()
    emit('progress', time=0, completed=0, energy_wh=0)
    model = create_model(robot_count=robots, order_count=orders, seed=0,
                         layout=warehouse(layout_name, layout_settings),
                         motion_graph=motion_graph(layout_name, drive_profiles, layout_settings),
                         full_cycle=True, rolling_passage='allow', crossing_stops='allow',
                         drive_profiles=drive_profiles, turn_profiles=turn_profiles, arrivals=arrivals,
                         dispatch=dispatch, arrival_predictor=arrival_predictor)
    energy = FleetEnergy(model, rack_mass=rack_mass, robot_mass=robot_mass)
    engine_type = workflow_engine_factory()
    frames, pending, sweeps = [], [], []
    previous_sweeps = {}
    roadmap = model.controller.roadmap
    phase_started = dict.fromkeys((robot.name for robot in model.robots), 0.)

    def frame(time):
        poses = []
        for robot in model.robots:
            x, y = robot.position_at(time)
            dx, dy = robot.direction_at(time)
            variables = robot._variable
            lift = float(variables.lift_up)
            if robot.phase == 'LiftRack':
                lift = (time - phase_started[robot.name]) / robot.lift_duration
            elif robot.phase == 'LowerRack':
                lift = 1 - (time - phase_started[robot.name]) / robot.lower_duration
            poses.append([round(x, 4), round(y, 4), round(atan2(dy, dx), 5),
                          str(variables.rack) if variables.rack is not None else None,
                          round(max(0., min(1., lift)), 4)])
        frames.append([time, poses, round(energy.watt_hours(time), 5)])

    class PlaybackEngine(engine_type):
        def do_animation(self):
            frame(self.tNow)

    if animation:
        graph = model.robots[0].graph
        emit('scene', robots=[r.name for r in model.robots], initial='Wait', phases=list(graph.V),
             edges=[[e.src, e.dst, e.attrs.kind, e.attrs.get('port')] for e in graph.edges()])
        for robot in model.robots:
            observe(robot, {edge: i for i, edge in enumerate(robot.graph.edges())}, pending, phase_started)
        engine = PlaybackEngine(model, TimeIntervalAnimation=.25)
        sweeps.extend(sweep_updates(roadmap, previous_sweeps, engine.tNow))
    else:
        engine = engine_type(model)
    engine.bVerbose = False
    next_report = started + 2
    while isfinite(model.tNext):
        engine.execute_one_step()
        if animation:
            sweeps.extend(sweep_updates(roadmap, previous_sweeps, engine.tNow))
        now = monotonic()
        if now - started > MAX_RUN_SECONDS:
            emit('error', message='The run reached its time limit. Reduce the number of robots or orders and try again.')
            return
        if len(frames) >= 12 or len(pending) >= 100 or len(sweeps) >= 100 or now >= next_report:
            if frames or pending or sweeps:
                emit('trace', frames=frames, transitions=pending, sweeps=sweeps)
                frames.clear()
                pending.clear()
                sweeps.clear()
            emit('progress', time=engine.tNow, completed=model.controller.completed_orders,
                 energy_wh=energy.watt_hours(engine.tNow))
            next_report = now + 2

    controller = model.controller
    if animation:
        frame(engine.tNow)
        emit('trace', frames=frames, transitions=pending, sweeps=sweeps)
    if controller.completed_orders != orders or any(s != 'home' for s in controller.robot_status.values()):
        emit('error', message='The model stopped before all orders were completed and all robots returned home.')
        return
    emit('result', time=engine.tNow, wall=monotonic()-started,
         shipped=controller.shipped_orders, returned=controller.completed_orders,
         counts=controller.robot_counts, energy_wh=energy.watt_hours(engine.tNow))


class Handler(BaseHTTPRequestHandler):
    def reply(self, content, content_type, status=200):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def json_reply(self, data, status=200):
        self.reply(json.dumps(data, ensure_ascii=False).encode(), 'application/json', status)

    def do_GET(self):
        url = urlsplit(self.path)
        if url.path == '/api/layout':
            try:
                query = parse_qs(url.query, keep_blank_values=True)
                settings = parse_layout_settings({key: int(value) for key, (value,) in query.items()}) \
                    if url.query else DEFAULT_LAYOUT_SETTINGS
                self.json_reply(layout_payload(LIVE_LAYOUT, settings))
            except ValueError:
                self.json_reply({'message': 'Choose 1–12 workdesks and 0–4 buffer lines per side.'}, 400)
            return
        routes = {'/': ('index.html', 'text/html'), '/app.js': ('app.js', 'text/javascript'),
                  '/style.css': ('style.css', 'text/css')}
        if self.path not in routes:
            self.send_error(404)
            return
        file, kind = routes[self.path]
        self.reply((PUBLIC / file).read_bytes(), f'{kind}; charset=utf-8')

    def do_POST(self):
        if self.path != '/api/run':
            self.send_error(404)
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 2048:
                raise ValueError('Invalid request size.')
            robots, orders, animation, specs = options(json.loads(self.rfile.read(size)))
        except ValueError as exc:
            self.json_reply({'message': str(exc)}, 400)
            return
        except OSError:
            self.json_reply({'message': 'Check your run settings.'}, 400)
            return
        if not RUN_SLOT.acquire(blocking=False):
            self.json_reply({'message': 'Another simulation is running. Try again shortly.'}, 429)
            return
        try:
            self.send_response(200)
            self.send_header('Content-Type', 'application/x-ndjson; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()

            def emit(kind, **data):
                message = json.dumps(dict(kind=kind, **data), ensure_ascii=False, separators=(',', ':'))
                self.wfile.write((message + '\n').encode())

            try:
                simulate(robots, orders, animation, emit, layout_name=LIVE_LAYOUT, **specs)
            except OSError:
                pass  # The browser disconnected.
            except Exception:
                logging.exception('RMFS run failed')
                emit('error', message='The simulation encountered an error.')
        finally:
            RUN_SLOT.release()


if __name__ == '__main__':
    host = os.environ.get('HOST', '127.0.0.1')
    port = int(os.environ.get('PORT', '8080'))
    print(f'SOCS RMFS listening at http://{host}:{port}', flush=True)
    ThreadingHTTPServer((host, port), Handler).serve_forever()
