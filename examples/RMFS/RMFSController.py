"""One DEVSph controller containing TrafficManager and the shared RoadMap."""

from math import dist, inf, isfinite, atan2, degrees
from heapq import heappush, heappop
from collections import deque
from itertools import combinations, islice, pairwise
from random import Random

from socs.devs import DEVSph
from socs.devs.TESBase import PortValue

from .RoadMap import RoadMap
from .TrafficManager import TrafficManager
from .WarehouseTrafficManager import WarehouseTrafficManager
from socs.spatial import Path, PathPosition, Subpath
from .planar_geometry import TuplePath, sweep_2d, include_path_points
from .snapshot_state import copy_state
from .dispatch import match_layers


class RMFSController(DEVSph):
    def __init__(self, paths, tuple_path, *, planning_error=None,
                 event_release=False, footprints=None, command_blocks=None,
                 layout=None, rack_positions=None, motion_graph=None, seed=0,
                 initial_headings=None, full_cycle=False, workstations=None,
                 service_duration=3.0, departure_policy='destination-clear', safe_prefix=False,
                 motion_extension=True, flexible_crossing=False, crossing_policy='fifo',
                 traffic_manager_type=TrafficManager, dispatch=None, arrival_predictor=None):
        super().__init__("RMFSController")
        self.planning_error = planning_error
        self.initial_paths = dict(paths)
        self.full_cycle = full_cycle
        if departure_policy not in ('destination-clear', 'advance'):
            raise ValueError('Unknown departure policy.')
        if departure_policy == 'advance' and not full_cycle:
            raise ValueError('The advance departure policy currently requires full_cycle=True.')
        self.departure_policy = departure_policy
        self.workstations = dict(workstations or {})
        self.service_duration = service_duration
        if full_cycle and (not self.workstations or not isfinite(service_duration) or service_duration <= 0):
            raise ValueError("Full-cycle orders need workstations and a positive service duration.")
        self.order_mode = rack_positions is not None
        self.rack_positions = dict(rack_positions or {})
        self.seed = seed
        self.dispatch = dispatch
        self.arrival_predictor = arrival_predictor
        if dispatch is not None:
            if not full_cycle or type(dispatch.get('candidate_racks')) is not int or dispatch['candidate_racks'] not in (1, 2):
                raise ValueError("Dispatch options require full-cycle orders and one or two candidate racks.")
            if any(dispatch.get(key) not in ('single', 'multiple') for key in ('rack_matching', 'station_matching')):
                raise ValueError("Unknown dispatch matching mode.")
            if dispatch.get('criterion') not in ('fifo', 'random', 'distance', 'eta'):
                raise ValueError("Unknown dispatch selection criterion.")
            if dispatch['criterion'] == 'eta' and arrival_predictor is None:
                raise ValueError("The expected arrival time option requires a trained arrival predictor.")
        self.batch_dispatch = dispatch is not None and 'multiple' in (
            dispatch['rack_matching'], dispatch['station_matching'])
        self.initial_headings = dict(initial_headings or {})
        self.roadmap = RoadMap(paths,footprints=footprints,layout=layout)
        self.path_planner = None
        if self.order_mode:
            if not motion_graph or not self.rack_positions:
                raise ValueError("Order mode needs a motion graph and rack positions.")
            if len(set(self.roadmap.footprints.values())) != 1:
                raise ValueError("Initial rack dispatch currently uses one common fleet envelope.")
            from .RobotPathPlanner import RobotPathPlanner
            self.path_planner = RobotPathPlanner(self.roadmap, motion_graph)
            self.add_input_ports("?orders")
            self._reset_orders()
        self.traffic_manager = traffic_manager_type(self.roadmap, tuple_path,
                                             event_release=event_release,footprints=footprints,
                                             command_blocks=command_blocks, preorient=True,
                                             safe_prefix=safe_prefix,motion_extension=motion_extension,
                                             flexible_crossing=flexible_crossing,
                                             crossing_policy=crossing_policy)
        self.add_phase("Command", tau=0, initial=True)
        self.add_phase("Wait", tau=lambda m: m._wait_delay())
        self.add_internal_transition("Command", "Wait")
        if full_cycle:
            self.add_internal_transition("Wait", "Command", action=RMFSController._work_finished)
        for name in paths:
            self.add_output_ports(f"!{name}", f"!orient_{name}", f"!extend_{name}")
            self.add_input_ports(f"?{name}", f"?arrived_{name}",
                                 f"?rotation_started_{name}", f"?rotation_finished_{name}",
                                 f"?collision_{name}", f"?passage_request_{name}")
            if full_cycle:
                self.add_output_ports(f"!lift_{name}", f"!lower_{name}")
                self.add_input_ports(f"?lifted_{name}", f"?lowered_{name}")

    def set_initial_state(self):
        super().set_initial_state()
        if self.order_mode:
            self._reset_orders()
            self.roadmap.paths = dict(self.initial_paths)
            self.traffic_manager.tuple_path = TuplePath(tuple(self.initial_paths), ())
            self.traffic_manager.command_blocks = None
            self.traffic_manager._build_tasks()
        self.traffic_manager.reset(self.tNow)
        for name, path in self.initial_paths.items():
            heading = self.initial_headings.get(name)
            if heading is None and len(path.vertices) > 1:
                a,b = path.vertices[:2]
                heading = degrees(atan2(b[1]-a[1],b[0]-a[0]))
            if heading is not None:
                self.roadmap.robots[name]['heading_deg'] = heading
        if self.traffic_manager.task_control:
            self.traffic_manager.reconsider(self.tNow)
        if self.planning_error:
            self.traffic_manager.done = False
            self.traffic_manager.halted = True
        self.phase = "Command" if self.traffic_manager.has_commands else "Wait"

    def delta_x(self, event):
        # A report can fill the command buffer. The target phase depends on
        # the post-report buffer, so this hook implements the external graph.
        if event is None:
            return False
        if self.full_cycle:
            self.seen_orders = set()
            return self._cycle_event(event)
        manager = self.traffic_manager
        if self.order_mode and event.port == "?orders":
            self.receive_orders(event.value)
            old_phase = self.phase
            self.phase = "Command" if manager.has_commands else "Wait"
            return self.phase != old_phase or self.phase == "Command"
        for name in self.roadmap.paths:
            if event.port == f"?passage_request_{name}":
                manager.passage_request(name, event.value, self.tNow)
                break
            if event.port == f"?arrived_{name}":
                manager.arrived(name, event.value, self.tNow)
                if self.order_mode:
                    self.robot_status[name] = "at_rack"
                    self.order_history.append(dict(event="rack_arrival", time=self.tNow,
                                                   robot=name, **self.assignments[name]))
                break
            if event.port == f"?{name}":
                manager.leaving(name, event.value, self.tNow)
                break
            if event.port in (f"?rotation_started_{name}", f"?rotation_finished_{name}"):
                kind = "rotation_started" if "started" in event.port else "rotation_finished"
                manager.rotation_report(name, kind, event.value, self.tNow)
                break
            if event.port == f"?collision_{name}":
                manager.halt(name, event.value, self.tNow)
                break
        else:
            raise ValueError(f"Unknown controller report {event.port}.")
        old_phase = self.phase
        self.phase = "Command" if manager.has_commands else "Wait"
        return self.phase != old_phase or self.phase == "Command"

    def _reset_orders(self):
        self.pending_orders = deque()
        self.assignments = {}
        self.rack_reservations = {}
        self.robot_status = {name: "home" if self.full_cycle else "idle" for name in self.initial_paths}
        self.order_history = []
        self.received_orders = 0
        self.completed_orders = 0  # Reaching a rack is NOT completing an order.
        self.random = Random(self.seed)
        if self.full_cycle:
            self.service_commands = deque()
            self.work_events = []
            self.station_reservations = {}
            self.station_counts = dict.fromkeys(self.workstations, 0)
            self.robot_counts = dict.fromkeys(self.initial_paths, 0)
            self.shipped_orders = 0
            self.finished_assignments = []
            self.order_racks = {}
            self.rack_available = dict.fromkeys(self.rack_positions, 0.)
            self.robot_available = dict.fromkeys(self.initial_paths, 0.)
            self.station_available = dict.fromkeys(self.workstations, 0.)
            self.station_waiting = {}
            self.dispatch_pending = False
            self._station_route_context = None
            self._station_routes = {}

    def receive_orders(self, orders):
        """Initial batch only; later lifecycle/rolling dispatch is not implemented."""
        orders = tuple(orders)
        if self.received_orders:
            raise ValueError("This first dispatch experiment accepts one initial order batch.")
        if len(set(orders)) != len(orders):
            raise ValueError("Order IDs must be unique.")
        self.pending_orders.extend(orders)
        self.received_orders += len(orders)
        self.order_history.append(dict(event="orders_received", time=self.tNow, count=len(orders)))
        paths = {name: Path(name, (record["reported_position"],))
                 for name, record in self.roadmap.robots.items()}
        selected = []
        traffic_routes = []
        # FIFO orders, robot ID tie order, seeded random rack choice.
        for name in self.initial_paths:
            if not self.pending_orders:
                break
            candidates = [rack for rack in sorted(self.rack_positions, key=repr)
                          if rack not in self.rack_reservations]
            self.random.shuffle(candidates)
            blocked = [r["reported_position"] for other, r in self.roadmap.robots.items()
                       if other != name]
            blocked += [a["rack_position"] for a in self.assignments.values()]
            for rack in candidates:
                assignment = dict(order=self.pending_orders[0], rack=rack,
                                  rack_position=tuple(self.rack_positions[rack]))
                try:
                    route = self.path_planner.plan(name, assignment, blocked_positions=blocked,
                                                   traffic_routes=traffic_routes)
                except ValueError:
                    continue
                self.pending_orders.popleft()
                self.assignments[name] = assignment
                self.rack_reservations[rack] = name
                self.robot_status[name] = "to_rack" if len(route) > 1 else "at_rack"
                paths[name] = Path(name, route)
                if len(route) > 1:
                    selected.append(name)
                    traffic_routes.append(Subpath(paths[name], PathPosition(0),
                                                  PathPosition(len(route) - 1)))
                self.order_history.append(dict(event="assigned", time=self.tNow,
                                               robot=name, **assignment))
                break
            else:
                self.order_history.append(dict(event="dispatch_blocked", time=self.tNow, robot=name))
        # A simple, validated completion certificate for just this first leg.
        # Endpoint avoidance permits serialization; event release still admits
        # disjoint runs concurrently and starts others after measured clearance.
        rows, finished = [], set()
        for mover in selected:
            row = tuple(Subpath(path, PathPosition(0), PathPosition(len(path.vertices)-1))
                        if name == mover else path.point(len(path.vertices)-1 if name in finished else 0)
                        for name, path in paths.items())
            sweeps = [sweep_2d(part, self.roadmap.footprints[name], self.roadmap.policy)
                      for name, part in zip(paths, row)]
            if any(a.intersects(b, self.roadmap.policy.tolerance) for a, b in combinations(sweeps, 2)):
                raise ValueError("Initial rack-dispatch certificate contains interfering waits.")
            rows.append(row)
            finished.add(mover)
        self.traffic_manager.install_plan(paths, TuplePath(tuple(paths), tuple(rows)), self.tNow)

    def _wait_delay(self):
        if not self.full_cycle or self.traffic_manager.halted:
            return inf
        if self.dispatch_pending:
            return 0.
        if not self.work_events:
            return inf
        return max(0., self.work_events[0][0]-self.tNow)

    def _cycle_log(self, event, name=None, **values):
        self.order_history.append(dict(event=event, time=self.tNow, robot=name,
                                       **self.assignments.get(name, {}), **values))

    def _target_clear(self, name, position):
        point = Path("destination", (tuple(position),)).point(0)
        target = sweep_2d(point, self.roadmap.footprints[name], self.roadmap.policy)
        return all(not target.intersects(sweep_2d(self.roadmap.remaining_subpath(other),
                       self.roadmap.footprints[other], self.roadmap.policy), self.roadmap.policy.tolerance)
                   for other in self.roadmap.paths if other != name)

    def _plan_leg(self, name, goal, *, loaded, distance_only=False):
        blocked = []
        if self.departure_policy == 'destination-clear':
            if not self._target_clear(name, goal):
                return None
            blocked = [record["reported_position"] for other, record in self.roadmap.robots.items()
                       if other != name]
            blocked += [path.vertices[-1] for other, path in self.roadmap.paths.items() if other != name]
        traffic_routes = (self.roadmap.remaining_subpath(other)
                          for other in self.roadmap.paths if other != name)
        try:
            return self.path_planner.plan(name, {"goal_position": goal},
                                          blocked_positions=blocked, loaded=loaded,
                                          traffic_routes=traffic_routes, distance_only=distance_only)
        except ValueError:
            return None

    def _start_leg(self, name, goal, status, *, loaded, route=None):
        route = self._plan_leg(name, goal, loaded=loaded) if route is None else route
        if route is None:
            return False
        self.robot_status[name] = status
        self._cycle_log("leg_planned", name, leg=status, path=route, loaded=loaded)
        if len(route) == 1:
            self._leg_arrived(name)
        else:
            self.traffic_manager.append_route(name, Path(name, route), self.tNow,
                                              advance=self.departure_policy == 'advance' or self.traffic_manager.safe_prefix)
        return True

    def _dispatch_cycle_orders(self):
        if self.dispatch is not None:
            self._dispatch_selected_orders()
            return
        idle = sorted((n for n, s in self.robot_status.items() if s in ("idle", "home")),
                      key=lambda n: (self.robot_counts[n], n))
        for name in idle:
            if not self.pending_orders:
                break
            candidates = [r for r in sorted(self.rack_positions, key=repr) if r not in self.rack_reservations]
            self.random.shuffle(candidates)
            for rack in candidates:
                goal = tuple(self.rack_positions[rack])
                route = self._plan_leg(name, goal, loaded=False)
                if route is None:
                    continue
                self._assign_rack(name, rack, route)
                break

    def _assign_rack(self, name, rack, route):
        goal = tuple(self.rack_positions[rack])
        order = self.pending_orders.popleft()
        self.order_racks.pop(order, None)
        self.assignments[name] = dict(order=order, rack=rack, rack_position=goal)
        self.rack_reservations[rack] = name
        self._cycle_log("assigned", name)
        self._start_leg(name, goal, "to_rack", loaded=False, route=route)

    def _route_cost(self, name, route, *, loaded, fifo_rank):
        criterion = self.dispatch['criterion']
        if criterion == 'distance':
            return sum(dist(a, b) for a, b in pairwise(route))
        if criterion == 'eta':
            return self.arrival_predictor(self, name, route, loaded)
        if criterion == 'random':
            return self.random.random()
        return fifo_rank

    def _dispatch_selected_orders(self):
        robots = sorted((name for name, status in self.robot_status.items() if status in ('idle', 'home')),
                        key=lambda name: (self.robot_available[name], name))
        racks = sorted((rack for rack in self.rack_positions if rack not in self.rack_reservations),
                       key=lambda rack: (self.rack_available[rack], repr(rack)))
        if not robots or not racks or not self.pending_orders:
            return
        # Freeze each order's candidates before committing any assignments.
        # A retry may wait for a reserved candidate to return.
        population = sorted(racks, key=repr)
        for order in self.pending_orders:
            if order not in self.order_racks:
                rng = Random(f'{self.seed}:rack-candidates:{order}')
                self.order_racks[order] = rng.sample(population, min(len(racks), self.dispatch['candidate_racks']))
        distance_only = self.dispatch['criterion'] == 'distance'
        multiple = self.dispatch['rack_matching'] == 'multiple'
        while robots and racks and self.pending_orders:
            orders = list(islice(self.pending_orders, len(robots) if multiple else 1))
            candidates = {order: set(self.order_racks[order]) for order in orders}
            eligible = set.union(*candidates.values())
            routes, costs = {}, []
            for rack_rank, rack in enumerate(racks):
                if rack not in eligible:
                    continue
                for robot_rank, name in enumerate(robots):
                    route = self._plan_leg(name, tuple(self.rack_positions[rack]), loaded=False,
                                           distance_only=distance_only)
                    if route is not None:
                        routes[name, rack] = route
                        cost = self._route_cost(name, route, loaded=False,
                                                fifo_rank=robot_rank * len(racks) + rack_rank)
                        costs.append((rack, name, cost))
            matches = match_layers(orders, (
                [(order, rack, 0.) for order in orders for rack in racks if rack in candidates[order]],
                costs,
            ))
            if not matches:
                return
            for index, (_, rack, name) in enumerate(matches):
                # Earlier assignments can change route clearance in this batch.
                route = routes[name, rack] if index == 0 else self._plan_leg(
                    name, tuple(self.rack_positions[rack]), loaded=False, distance_only=distance_only)
                if route is None:
                    return
                self._assign_rack(name, rack, route)
                robots.remove(name)
                racks.remove(rack)
            if multiple:
                return

    def _leg_arrived(self, name):
        status = self.robot_status[name]
        if status == "to_rack":
            self.robot_status[name] = "waiting_station"
            self.station_waiting[name] = self.tNow
            self._cycle_log("rack_arrival", name)
        elif status == "to_station":
            self.robot_status[name] = "processing"
            heappush(self.work_events, (self.tNow+self.service_duration, name))
            self._cycle_log("service_started", name)
        elif status == "returning":
            self.robot_status[name] = "lowering"
            self.service_commands.append(PortValue(f"!lower_{name}", self.assignments[name]["rack"]))
            self._cycle_log("rack_return_arrival", name)
        elif status == "to_home":
            self.robot_status[name] = "home"
            self.robot_available[name] = self.tNow
            self._cycle_log("home_arrival", name)
        else:
            raise ValueError(f"Unexpected movement completion in {status}.")

    def _release_departed_stations(self):
        for station, owner in list(self.station_reservations.items()):
            if not self.assignments.get(owner, {}).get("shipped"):
                continue
            point = Path("station", (self.workstations[station],)).point(0)
            region = sweep_2d(point, self.roadmap.footprints[owner], self.roadmap.policy)
            remaining = sweep_2d(self.roadmap.remaining_subpath(owner),
                                 self.roadmap.footprints[owner], self.roadmap.policy)
            if not region.intersects(remaining, self.roadmap.policy.tolerance):
                del self.station_reservations[station]
                self.station_available[station] = self.tNow
                self._cycle_log("station_released", owner, station_id=station)

    def _advance_cycle(self):
        if self.traffic_manager.halted:
            return
        self._release_departed_stations()
        self._dispatch_cycle_orders()
        if self.dispatch is not None:
            self._dispatch_selected_stations()
        for name in self.robot_status:
            status = self.robot_status[name]
            assignment = self.assignments.get(name)
            if status == "waiting_station" and self.dispatch is None:
                # Reserve a clear station BEFORE lifting. Plan its route only
                # after the plant confirms lifting has actually finished.
                stations = sorted((s for s in self.workstations if s not in self.station_reservations),
                                  key=lambda s: (self.station_counts[s], s))
                for station in stations:
                    if (self.departure_policy == 'destination-clear' and
                            not self._target_clear(name, self.workstations[station])):
                        continue
                    self._reserve_station(name, station)
                    break
            elif status == "waiting_station_route":
                goal = self.workstations[assignment["station"]]
                if self.dispatch is not None and self.dispatch['criterion'] == 'distance':
                    route = self._plan_leg(name, goal, loaded=True, distance_only=True)
                    if route is not None:
                        self._start_leg(name, goal, "to_station", loaded=True, route=route)
                else:
                    self._start_leg(name, goal, "to_station", loaded=True)
            elif status == "waiting_return_route":
                self._start_leg(name, assignment["rack_position"], "returning", loaded=True)
            elif status in ("idle", "home") and not self.pending_orders:
                home = self.initial_paths[name].vertices[0]
                if tuple(self.roadmap.robots[name]["reported_position"]) == home:
                    self.robot_status[name] = "home"
                else:
                    self._start_leg(name, home, "to_home", loaded=False)

    def _reserve_station(self, name, station):
        assignment = self.assignments[name]
        assignment["station"] = station
        self.station_reservations[station] = name
        self.station_counts[station] += 1
        self.station_waiting.pop(name, None)
        self.robot_status[name] = "lifting"
        self.service_commands.append(PortValue(f"!lift_{name}", assignment["rack"]))
        self._cycle_log("station_reserved", name)

    def _dispatch_selected_stations(self):
        waiting = sorted(self.station_waiting, key=lambda name: (self.station_waiting[name], name))
        stations = sorted((s for s in self.workstations if s not in self.station_reservations),
                          key=lambda s: (self.station_available[s], s))
        distance_only = self.dispatch['criterion'] == 'distance'
        costs = []
        if waiting and stations:
            # A station reservation does not move a robot or change its path.
            # Cache route feasibility, including failures, for an unchanged roadmap.
            context = (
                self.departure_policy, distance_only, self.roadmap.policy,
                tuple((name, path, self.roadmap.robots[name]['released_progress'],
                       tuple(self.roadmap.robots[name]['reported_position']),
                       self.roadmap.footprints[name])
                      for name, path in self.roadmap.paths.items()),
            )
            if context != self._station_route_context:
                self._station_route_context = context
                self._station_routes.clear()
        for name in waiting:
            heading = self.roadmap.robots[name].get('heading_deg')
            for rank, station in enumerate(stations):
                goal = tuple(self.workstations[station])
                key = name, goal, heading
                if key not in self._station_routes:
                    self._station_routes[key] = self._plan_leg(name, goal, loaded=True,
                                                               distance_only=distance_only)
                route = self._station_routes[key]
                if route is not None:
                    costs.append((name, station, self._route_cost(name, route, loaded=True, fifo_rank=rank)))
        if self.dispatch['station_matching'] == 'multiple':
            for name, station in match_layers(waiting, (costs,), strict_prefix=False):
                self._reserve_station(name, station)
        else:
            for name in waiting:
                choices = [(cost, station) for robot, station, cost in costs
                           if robot == name and station not in self.station_reservations]
                if choices:
                    self._reserve_station(name, min(choices)[1])

    def _work_finished(self, event):
        self.dispatch_pending = False
        while self.work_events and self.work_events[0][0] <= self.tNow+1e-9:
            _, name = heappop(self.work_events)
            if self.robot_status[name] != "processing":
                raise ValueError("Unexpected station service completion.")
            self.assignments[name]["shipped"] = True
            self.shipped_orders += 1
            self.robot_counts[name] += 1
            self.robot_status[name] = "waiting_return_route"
            self._cycle_log("shipped", name)
        self._advance_cycle()

    def _cycle_event(self, event):
        manager = self.traffic_manager
        if event.port == "?warehouse_push_choice":
            manager.choose_push(event.value, self.tNow)
        elif event.port == "?orders":
            orders = tuple(event.value)
            if len(set(orders)) != len(orders) or self.seen_orders.intersection(orders):
                raise ValueError("Expected unique order IDs.")
            self.seen_orders.update(orders)
            self.received_orders += len(orders)
            self.pending_orders.extend(orders)
            self._cycle_log("orders_received", count=len(orders))
        else:
            for name in self.roadmap.paths:
                if event.port == f"?passage_request_{name}":
                    manager.passage_request(name, event.value, self.tNow)
                    break
                if event.port == f"?arrived_{name}":
                    path = self.roadmap.paths[name].vertices
                    approved = self.roadmap.robots[name]['approved_path']
                    command_path = approved.coordinates()
                    if len(command_path) > 1:
                        a, b = command_path[-2:]
                        self.roadmap.robots[name]["heading_deg"] = degrees(atan2(b[1]-a[1], b[0]-a[0]))
                    manager.arrived(name, event.value, self.tNow)
                    if tuple(event.value) == path[-1]:
                        self._leg_arrived(name)
                    else:
                        self._cycle_log('waypoint_wait', name, position=tuple(event.value))
                    break
                if event.port == f"?{name}":
                    manager.leaving(name, event.value, self.tNow)
                    break
                if event.port in (f"?rotation_started_{name}", f"?rotation_finished_{name}"):
                    kind = "rotation_started" if "started" in event.port else "rotation_finished"
                    manager.rotation_report(name, kind, event.value, self.tNow)
                    break
                if event.port == f"?lifted_{name}":
                    if self.robot_status[name] != "lifting" or event.value != self.assignments[name]["rack"]:
                        raise ValueError("Unexpected lift completion.")
                    self.robot_status[name] = "waiting_station_route"
                    self.roadmap.robots[name]["lift_up"] = True
                    self._cycle_log("lifted", name)
                    break
                if event.port == f"?lowered_{name}":
                    if self.robot_status[name] != "lowering" or event.value != self.assignments[name]["rack"]:
                        raise ValueError("Unexpected lower completion.")
                    self._cycle_log("returned", name)
                    self.finished_assignments.append(dict(robot=name, time=self.tNow, **self.assignments[name]))
                    rack = self.assignments[name]["rack"]
                    del self.rack_reservations[rack]
                    self.rack_available[rack] = self.tNow
                    del self.assignments[name]
                    self.completed_orders += 1
                    self.roadmap.robots[name]["lift_up"] = False
                    self.robot_status[name] = "idle"
                    self.robot_available[name] = self.tNow
                    break
                if event.port == f"?collision_{name}":
                    manager.halt(name, event.value, self.tNow)
                    self.service_commands.clear()
                    self.work_events.clear()
                    break
            else:
                raise ValueError(f"Unknown controller report {event.port}.")
        if self.batch_dispatch:
            self.dispatch_pending = not manager.halted
        else:
            self._advance_cycle()
        self.phase = "Command" if manager.has_commands or self.service_commands else "Wait"
        return True  # Service deadlines may change even if the phase stays Wait.

    def delta_y(self):
        points = (self.roadmap.layout or {}).get('control_points', {}).values()
        outputs = [(PortValue(f"!extend_{command['robot']}", dict(command['extension'],
                        path=include_path_points(command['extension']['path'], points)))
                    if 'extension' in command else
                    PortValue(f"!orient_{command['robot']}", command['orientation'])
                    if 'orientation' in command else
                    PortValue(f"!{command['robot']}", include_path_points(command['path'], points)))
                   for command in self.traffic_manager.emit_commands(self.tNow)]
        if self.full_cycle and self.phase == "Command":
            outputs.extend(self.service_commands)
            self.service_commands.clear()
        super().delta_y()
        return outputs or None

    def get_snapshot(self):
        state = dict(phase=self.phase, manager=self.traffic_manager.get_snapshot())
        if self.order_mode:
            state["orders"] = copy_state(dict(pending_orders=self.pending_orders,
                assignments=self.assignments, rack_reservations=self.rack_reservations,
                robot_status=self.robot_status, order_history=self.order_history,
                received_orders=self.received_orders, completed_orders=self.completed_orders,
                random_state=self.random.getstate()))
            if self.full_cycle:
                state["cycle"] = copy_state({name: getattr(self, name) for name in (
                    "service_commands", "work_events", "station_reservations", "station_counts",
                    "robot_counts", "shipped_orders", "finished_assignments", "seen_orders",
                    "order_racks", "rack_available", "robot_available", "station_available",
                    "station_waiting", "dispatch_pending")})
        return state

    def set_snapshot(self, state):
        self.phase = state["phase"]
        self.traffic_manager.set_snapshot(state["manager"])
        if self.order_mode:
            orders = copy_state(state["orders"])
            self.random.setstate(orders.pop("random_state"))
            for name, value in orders.items():
                setattr(self, name, value)
            if self.full_cycle:
                for name, value in copy_state(state["cycle"]).items():
                    setattr(self, name, value)

    def _copy_snapshot_state(self, state):
        if type(self) is RMFSController and type(self.traffic_manager) in (
            TrafficManager, WarehouseTrafficManager
        ):
            # Both snapshot hooks already isolate every mutable container.
            return state
        return super()._copy_snapshot_state(state)

    def get_state(self):
        return self.get_snapshot()

    def set_state(self, state):
        self.set_snapshot(state)
