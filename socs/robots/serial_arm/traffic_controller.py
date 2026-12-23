"""Event-driven traffic control for prevalidated serial-arm routes."""

from dataclasses import dataclass, field
from graphlib import TopologicalSorter
from math import inf

from socs.devs import DEVSph
from socs.devs.TESBase import PortValue
from socs.planning import MotionCompleted


@dataclass(frozen=True)
class PointPassed:
    """Non-stopping passage at an elapsed offset in a particular approved block."""
    robot: int
    start: int
    offset: int


@dataclass
class WeldRoadMap:
    """Shared execution state. Approvals never count as observed arrivals."""
    run: object
    job_state: dict = field(default_factory=dict)
    completed: set = field(default_factory=set)
    passed: set = field(default_factory=set)
    pending: list = field(default_factory=list)
    active: dict = field(default_factory=dict)
    finished: set = field(default_factory=set)
    history: list = field(default_factory=list)


class TrafficManager:
    """Admit ready blocks in report order. Reserve named zones until the next stop."""

    def __init__(self, routes, zones=None, prerequisites=None, passages=()):
        self.routes = tuple(map(tuple, routes))
        if not self.routes or not all(self.routes):
            raise ValueError("Every arm needs a route.")
        self.zones = {key: frozenset(names) for key, names in (zones or {}).items()}
        self.blocks = {}
        self.reports = {}
        order = TopologicalSorter()
        for i, route in enumerate(self.routes):
            if route[0].rounding or route[-1].rounding or route[-1].wait:
                raise ValueError("Routes need stopped endpoints and a terminal point without a wait.")
            reports = []
            start = 0
            for j, p in enumerate(route):
                signal = MotionCompleted(i, j)
                if p.emit is not None and p.emit != signal:
                    raise ValueError("Completion ID does not match its waypoint.")
                if not p.rounding or p.emit:
                    reports.append(signal)
                if j:
                    before = route[j-1]
                    order.add(signal, MotionCompleted(i, j-1))
                    if before.wait:
                        order.add(signal, before.wait_for)
                    if not p.rounding:
                        self.blocks[i, start] = j
                        start = j
            self.reports[i] = tuple(reports)
        if self.zones.keys() - self.blocks.keys():
            raise ValueError("Zone reservations must start at a departure point.")
        emitted = {s for signals in self.reports.values() for s in signals}
        self.passages = frozenset(passages)
        for event in self.passages:
            key = (event.robot, event.start)
            if key not in self.blocks or event.offset <= 0:
                raise ValueError("Invalid passage location.")
            order.add(event, MotionCompleted(*key))
            order.add(MotionCompleted(key[0], self.blocks[key]), event)
        self.prerequisites = {k: frozenset(v) for k, v in (prerequisites or {}).items()}
        for (robot, start), signals in self.prerequisites.items():
            if (robot, start) not in self.blocks or not signals <= (emitted | self.passages):
                raise ValueError("Invalid departure or missing prerequisite.")
            order.add(MotionCompleted(robot, start+1), *signals)
        for route in self.routes:
            for point in route:
                if point.wait and point.wait_for not in emitted:
                    raise ValueError("Missing completion signal.")
        order.prepare()  # Arrival precedes any wait at that same point.

    def report(self, board, signal, time):
        i, j = signal.robot, signal.waypoint
        if signal in board.completed:
            return
        if j and (i not in board.active or j > board.active[i][1]):
            raise ValueError("Arrival outside the approved block.")
        board.completed.add(signal)
        board.history.append((time, "arrival", i, j))
        if self.routes[i][j].rounding:
            return
        if i in board.active:
            (robot, start), _ = board.active.pop(i)
            board.job_state[board.run, robot, start].update(
                status="completed", done_s=time, released=True, release_s=time)
        if (i, j) in self.blocks:
            board.pending.append((i, j))
            board.job_state[board.run, i, j] = dict(
                robot=i, status="ready", ready_s=time, start_s=None, done_s=None,
                released=False, release_s=None)
        else:
            board.finished.add(i)

    def passage(self, board, event, time):
        # Passing does not close a job, free its zones or advance the robot.
        if event not in self.passages or event in board.passed:
            return False
        active = board.active.get(event.robot)
        if not active or active[0] != (event.robot, event.start):
            return False
        job = board.job_state[board.run, event.robot, event.start]
        if time < job['start_s'] + event.offset:
            return False
        board.passed.add(event)
        board.history.append((time, "passed", event.robot, event.start, event.offset))
        return True

    def grants(self, board, time):
        occupied = {zone for key, _ in board.active.values() for zone in self.zones.get(key, ())}
        approved = []
        for key in board.pending.copy():
            i, j = key
            point = self.routes[i][j]
            if point.wait and point.wait_for not in board.completed:
                continue
            if not self.prerequisites.get(key, frozenset()) <= (board.completed | board.passed):
                continue
            zones = self.zones.get(key, frozenset())
            if not occupied.isdisjoint(zones):
                continue
            occupied.update(zones)
            board.active[i] = (key, self.blocks[key])
            board.job_state[board.run, i, j].update(status="approved", start_s=time)
            board.pending.remove(key)
            board.history.append((time, "grant", i, j))
            approved.append(key)
        return approved


class MultiRobotDEVSController(DEVSph):
    """One controller per plan execution. No polling or inter-robot couplings."""

    def __init__(self, routes, run, *, zones=None, prerequisites=None, passages=()):
        super().__init__("traffic", variables={"roadmap": WeldRoadMap(run), "launch": True})
        self.manager = TrafficManager(routes, zones, prerequisites, passages)
        self.run = run
        self.add_phase("Dispatch", tau=0, initial=True)
        self.add_phase("Listening", tau=inf)
        self.add_phase("Stopping", tau=0)
        self.add_phase("Halted", tau=inf)
        self.add_input_ports("?stop")
        for i in self.manager.reports:
            self.add_input_ports(f"?completed{i}")
            if any(p.robot == i for p in self.manager.passages):
                self.add_input_ports(f"?passed{i}")
            self.add_output_ports(f"!route{i}", f"!grant{i}", f"!stop{i}")

    @property
    def roadmap(self):
        return self._variable.roadmap

    def connect(self, cell, robots):
        if len(robots) != len(self.manager.routes):
            raise ValueError("Robot count does not match plan.")
        for i, robot in enumerate(robots):
            if robot.controller_index != i:
                raise ValueError("Controller index must match the robot's route.")
            if any(p.robot == i for p in self.manager.passages):
                cell.add_couples(((robot, "!point_passed"), (self, f"?passed{i}")))
            cell.add_couples(
                ((self, f"!route{i}"), (robot, "?route")),
                ((self, f"!grant{i}"), (robot, "?grant")),
                ((self, f"!stop{i}"), (robot, "?stop")),
                ((robot, "!motion_completed"), (self, f"?completed{i}")),
            )

    def delta_x(self, event):
        if self.phase == "Halted":
            return False
        if event.port == "?stop":
            self.phase = "Stopping"
            return True
        if self.phase == "Stopping":
            return False
        run, signal = event.value
        if isinstance(signal, PointPassed):
            if run != self.run or event.port != f"?passed{signal.robot}":
                return False
            if not self.manager.passage(self.roadmap, signal, self.tNow):
                return False
            self.phase = "Dispatch"
            return True
        if run != self.run or event.port != f"?completed{signal.robot}":
            return False
        if signal not in self.manager.reports[signal.robot] or signal in self.roadmap.completed:
            return False
        self.manager.report(self.roadmap, signal, self.tNow)
        self.phase = "Dispatch"
        return True

    def delta_y(self):
        if self.phase == "Stopping":
            self.phase = "Halted"
            return [PortValue(f"!stop{i}") for i in self.manager.reports]
        self.phase = "Listening"
        if self._variable.launch:
            self._variable.launch = False
            return [PortValue(f"!route{i}", (self.run, route))
                    for i, route in enumerate(self.manager.routes)]
        return [PortValue(f"!grant{i}", (self.run, j))
                for i, j in self.manager.grants(self.roadmap, self.tNow)]

