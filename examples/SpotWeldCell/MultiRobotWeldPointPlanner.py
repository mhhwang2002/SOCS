"""Plan and simulate the two-robot, one-weld-per-robot door benchmark."""

from dataclasses import dataclass, replace
from heapq import heappop, heappush
from itertools import count, product
from math import inf

from socs.devs import DEVSph
from socs.spatial import Sweep, SweepReservationManager

from .WeldPointPlanner import (EDGES, FRAME_INTERVAL, WELD_STEPS, WeldPointPlanner,
                              joint_distance, motion_cost, sweeps_intersect)


@dataclass(frozen=True)
class WeldOperation:
    sweep: Sweep
    entry_pose: Sweep
    inbound: int
    outbound: int
    travel: float
    return_travel: float
    home_bound: float


class MultiRobotWeldPointPlanner:
    """Joint A* over the two fixture-clear candidate sets of the benchmark."""

    def __init__(self, arms, weld_indices):
        self.start, self.end, self.operations = [], [], []
        for arm, index in zip(arms, weld_indices, strict=True):
            start, end = arm.homes
            self.start.append(arm.sweep(start, parked=True))
            self.end.append(arm.sweep(end, parked=True))
            operations = []
            for posture in arm.candidates(arm.edge.welds[index]):
                inbound = arm.link(start, posture)
                outbound = arm.link(posture, end)
                if inbound and outbound:
                    operations.append(WeldOperation(
                        arm.sweep(posture), arm.sweep(posture, parked=True),
                        len(inbound) - 1, len(outbound) - 1, motion_cost(inbound),
                        motion_cost(outbound), joint_distance(posture.joints, end.joints),
                    ))
            if not operations:
                raise ValueError(f"{arm.edge.name} has no feasible posture for weld {index + 1}")
            self.operations.append(tuple(operations))
        self.crossings = {(a, d): int(sweeps_intersect(left.sweep, right.sweep))
                          for (a, left), (d, right) in product(
                              enumerate(self.operations[0]), enumerate(self.operations[1]))}

    def independent(self):
        return tuple(min(range(len(operations)), key=lambda i: (
            operations[i].travel + operations[i].return_travel)) for operations in self.operations)

    def score(self, pair):
        a, d = pair
        left, right = self.operations[0][a], self.operations[1][d]
        return self.crossings[pair], sum((left.travel, right.travel)) + sum(
            (left.return_travel, right.return_travel))

    def search(self, candidates):
        # Assign A, then D. The last edge finishes both returns home.
        serial = count()
        queue = [(0, 0., next(serial), 0., (), False)]
        while queue:
            crossings, _, _, travel, selected, home = heappop(queue)
            if home:
                return selected, (crossings, travel)
            if len(selected) == len(self.operations):
                total = self.score(selected)[1]
                heappush(queue, (crossings, total, next(serial), total, selected, True))
                continue
            for index in candidates[len(selected)]:
                child = (*selected, index)
                operation = self.operations[len(selected)][index]
                next_travel = travel + operation.travel
                bound = sum(self.operations[i][candidate].home_bound
                            for i, candidate in enumerate(child))
                heappush(queue, (self.crossings.get(child, 0), next_travel + bound,
                                 next(serial), next_travel, child, False))
        raise ValueError("No candidate pair")


class WeldExperiment(DEVSph):
    """Timed task model. Robots waiting for admission remain at their start homes."""

    def __init__(self, planner, pair, priority):
        super().__init__("Two-robot welding benchmark")
        self.planner = planner
        self.operations = tuple(planner.operations[i][candidate] for i, candidate in enumerate(pair))
        self.priority = priority

    def set_initial_state(self):
        self.manager = SweepReservationManager(dict(enumerate(self.planner.start)))
        self.events = [(0, "ready", robot) for robot in range(len(self.operations))]
        self.pending = set()
        self.started = {}
        self.completed = {}
        self.log = []
        self.tick = 0
        self.set_state(("Running", {}))

    def tau(self):
        return (self.events[0][0] - self.tick) if self.events else inf

    def delta_y(self):
        self.tick = self.events[0][0]
        while self.events and self.events[0][0] == self.tick:
            _, event, robot = heappop(self.events)
            operation = self.operations[robot]
            self.log.append((self.tick, robot, event))
            if event == "ready":
                self.pending.add(robot)
            elif event == "weld-start":
                heappush(self.events, (self.tick + WELD_STEPS, "release", robot))
            elif event == "release":
                self.manager.report_progress(robot, (robot, 0), 1, operation.entry_pose)
                # Retain the entry pose until the return motion reports home.
                heappush(self.events, (self.tick + operation.outbound, "home", robot))
            elif event == "home":
                self.manager.report_progress(robot, (robot, 0), 2, self.planner.end[robot])
                self.completed[robot] = self.tick
        for robot in self.priority:
            if robot not in self.pending:
                continue
            operation = self.operations[robot]
            if self.manager.request(robot, (robot, 0), (operation.sweep, operation.entry_pose)):
                continue
            self.pending.remove(robot)
            self.started[robot] = self.tick
            self.log.append((self.tick, robot, "admitted"))
            heappush(self.events, (self.tick + operation.inbound, "weld-start", robot))
        return ()


def main():
    # Both indices select the same horizontal coordinate on opposite edges.
    # Park D clear of A's local work envelope so either robot can go first.
    parked_d = (.32, -.30, .62)
    edges = EDGES[0], replace(EDGES[-1], start_home=parked_d, end_home=parked_d)
    planner = MultiRobotWeldPointPlanner(tuple(map(WeldPointPlanner, edges)), (3, 4))
    baseline = planner.independent()
    all_candidates = tuple(tuple(range(len(operations))) for operations in planner.operations)
    # Controlled case with unavoidable interference using real fixture-clear poses.
    # Evaluate every D pose that intersects the fixed, individually optimal A pose.
    restricted = ((baseline[0],), tuple(d for d in all_candidates[1]
                                       if planner.crossings[baseline[0], d]))
    if not planner.crossings[baseline] or not any(cost == 0 for cost in planner.crossings.values()):
        raise RuntimeError("The benchmark requires a crossing baseline and a clear alternative")
    for name, candidates in (("Full candidate sets", all_candidates), ("Restricted candidate sets", restricted)):
        pairs = tuple(product(*candidates))
        selected, score = planner.search(candidates)
        oracle = min(map(planner.score, pairs))
        if score != oracle:
            raise AssertionError(f"A* cost {score} differs from exhaustive cost {oracle}")
        print(f"{name}: {len(pairs)} pairs, {sum(planner.crossings[pair] for pair in pairs)} cross; "
              f"A* = exhaustive {score[0]} crossings, {score[1]:.4f} rad (pair {selected})")
        results = []
        for plan, pair in (("Independent", baseline), ("Lexicographic A*", selected)):
            for priority in ((0, 1), (1, 0)):
                simulation = WeldExperiment(planner, pair, priority)
                simulation.set_init_total_state(0)
                while simulation.tNext != inf:
                    simulation.Delta_y(simulation.tNext)
                label = f"{plan}, {'AD'[priority[0]]} first"
                if len(simulation.completed) != 2:
                    print(f"  {label}: blocked with {tuple('AD'[i] for i in sorted(simulation.pending))} pending")
                    continue
                makespan = max(simulation.completed.values())
                waits = tuple(simulation.started[i] for i in range(2))
                crossings, travel = planner.score(pair)
                results.append((makespan, sum(waits), travel, label))
                print(f"  {label}: {crossings} crossings, {travel:.4f} rad, "
                      f"wait A/D {waits[0] * FRAME_INTERVAL:.2f}/{waits[1] * FRAME_INTERVAL:.2f} s, "
                      f"makespan {makespan * FRAME_INTERVAL:.2f} s")
        if not results:
            raise RuntimeError(f"{name}: no execution completed")
        print(f"  Selected: {min(results, key=lambda result: result[:3])[-1]}")


if __name__ == "__main__":
    main()
