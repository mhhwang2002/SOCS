"""Search one robot's weld postures on the opening fixture."""

from argparse import ArgumentParser
from bisect import bisect_right
from dataclasses import dataclass
from functools import cache, cached_property
from graphlib import CycleError, TopologicalSorter
from heapq import heappop, heappush, nsmallest
from itertools import count, pairwise, permutations, product
from json import loads
from math import acos, dist, isfinite, radians
from pathlib import Path

from socs.spatial import AABB, Sweep

from .door_weld import (ASSET, EDGES, TCP, animate, collision_models, dot, fixture_hits,
                        fixture_obstacles, interpolate, link_meshes, pose_boxes,
                        tcp_pose)

JAW_STEPS = 16
TRANSFER_STEPS = 60
FRAME_INTERVAL = .02
WELD_DWELL_STEPS = 15
WELD_STEPS = 2 * JAW_STEPS + WELD_DWELL_STEPS
JOINT_SEARCH_LIMIT = 128


@dataclass(frozen=True)
class Posture:
    point: tuple
    twist: float
    joints: tuple
    weld_point: tuple | None = None


def joint_distance(a, b):
    return sum(abs(x - y) for x, y in zip(a, b, strict=True))


def motion_cost(motion):
    return sum(joint_distance(a, b) for a, b in pairwise(motion))


class WeldPointPlanner:
    def __init__(self, edge):
        self.edge = edge
        geometry = loads(ASSET.read_text(encoding="utf-8"))
        self.joints, self.links = collision_models(geometry)[edge.name]
        self.meshes = link_meshes(geometry)
        self.obstacles = fixture_obstacles()

    def clear(self, joints, closure, phase):
        boxes = pose_boxes(self.edge, joints, closure, self.joints, self.links)
        return not any(fixture_hits(self.edge, phase, boxes, self.links, self.meshes, self.obstacles))

    def trace(self, targets, seed=None, *, check_weld=False):
        motion = []
        for point, twist, closure, phase in targets:
            solutions = tuple(self.edge.angle_solutions(point, twist))
            if not solutions:
                return ()
            joints = min(solutions, key=lambda q: joint_distance(q, seed)) if seed is not None else solutions[0]
            if seed is not None and max(abs(a - b) for a, b in zip(seed, joints)) > .35:
                return ()
            if check_weld and not self.clear(joints, closure, phase):
                return ()
            motion.append(joints)
            seed = joints
        return tuple(motion)

    def candidates(self, point):
        states = []
        for angle in (0, -15, 15, -30, 30, -45, 45):
            twist = radians(angle)
            opened = tcp_pose(self.edge, point)
            for seed in self.edge.angle_solutions(opened, twist):
                posture = Posture(opened, twist, seed, point)
                if self.close_motion(posture, check_weld=True):
                    states.append(posture)
        return tuple(states)

    def close_motion(self, posture, *, check_weld=False):
        return self.trace(((tcp_pose(self.edge, posture.weld_point, i / JAW_STEPS),
                            posture.twist, i / JAW_STEPS, "Close")
                           for i in range(JAW_STEPS + 1)),
                          posture.joints, check_weld=check_weld)

    def transfer(self, source, target):
        # The TCP follows a straight line, with the gun open throughout.
        motion = self.trace(((interpolate(source.point, target.point, i / TRANSFER_STEPS),
                              interpolate((source.twist,), (target.twist,), i / TRANSFER_STEPS)[0],
                              0., "Transfer") for i in range(TRANSFER_STEPS + 1)), source.joints)
        if motion and joint_distance(motion[-1], target.joints) < 1e-7:
            return motion
        return ()

    def home_move(self, home, weld):
        return tuple(interpolate(home.joints, weld.joints, i / TRANSFER_STEPS)
                     for i in range(TRANSFER_STEPS + 1))

    @cached_property
    def layers(self):
        return tuple(self.candidates(point) for point in self.edge.welds)

    @cached_property
    def homes(self):
        return tuple(Posture(point, 0., self.edge.angles(point))
                     for point in (self.edge.start_home, self.edge.end_home))

    @cache
    def link(self, source, target):
        start, home = self.homes
        if source is start:
            return self.home_move(source, target)
        if target is home:
            return self.home_move(target, source)[::-1]
        return self.transfer(source, target)

    @cached_property
    def order_candidates(self):
        layers = self.layers
        if not all(layers):
            return ()
        start, home = self.homes

        @cache
        def tcp_gap(a, b):
            entry_a, _ = self.edge.tool_axes_at(a.point[0], a.twist)
            entry_b, _ = self.edge.tool_axes_at(b.point[0], b.twist)
            angle = acos(max(-1., min(1., dot(entry_a, entry_b))))
            return dist(a.point, b.point) + self.edge.scale * self.edge.gun_scale * TCP * angle

        @cache
        def gap(left, right):
            return min(tcp_gap(a, b) for a in left for b in right)

        def proxy(order):
            sets = ((start,), *(layers[i] for i in order), (home,))
            return sum(gap(left, right) for left, right in pairwise(sets))

        # There are eight welds in this example. Score every distinct order,
        # keeping one of each reverse pair for a shared home and symmetric proxy.
        orders = (order for order in permutations(range(len(layers)))
                  if start != home or order[0] < order[-1])

        shortlist = nsmallest(3, orders, key=lambda order: (proxy(order), order))
        baseline = tuple(range(len(layers)))
        if baseline not in shortlist:
            shortlist.append(baseline)
        return tuple((order, proxy(order)) for order in shortlist)

    @cache
    def plan(self, excluded=frozenset()):
        layers = tuple(tuple(p for p in layer if p not in excluded) for layer in self.layers)
        counts = tuple(map(len, layers))
        if not all(counts):
            return counts, (), None
        start, home = self.homes
        results = []
        for order, proxy in self.order_candidates:
            sets = ((start,), *(layers[i] for i in order), (home,))
            solution = shortest_postures(sets, self.link)
            if solution is not None:
                results.append((order, proxy, *solution))
        best = min(results, key=lambda result: result[2], default=None)
        return counts, tuple(results), best

    @cache
    def sweep(self, posture, *, parked=False):
        # Opening retraces closing, and dwell repeats the fully closed pose.
        motion = (posture.joints,) if parked else self.close_motion(posture)
        regions = tuple(box for i, q in enumerate(motion)
                        for _, box in pose_boxes(self.edge, q, i / JAW_STEPS,
                                                 self.joints, self.links))
        return Sweep(3, tuple(dict.fromkeys(regions)))


def shortest_postures(layers, link):
    """A* on ordered posture layers with additive absolute joint travel."""
    goal = layers[-1][0].joints
    start = (0, layers[0][0])
    serial = count()
    queue = [(joint_distance(start[1].joints, goal), next(serial), 0., start)]
    costs = {start: 0.}
    parents = {}
    while queue:
        _, _, cost, node = heappop(queue)
        if cost != costs[node]:
            continue
        index, posture = node
        if index == len(layers) - 1:
            path = []
            while node != start:
                previous, movement = parents[node]
                path.append((movement, node[1]))
                node = previous
            return cost, tuple(reversed(path))
        for target in layers[index + 1]:
            movement = link(posture, target)
            if not movement:
                continue
            score = cost + motion_cost(movement)
            child = (index + 1, target)
            if score < costs.get(child, float("inf")):
                costs[child] = score
                parents[child] = node, movement
                heappush(queue, (score + joint_distance(target.joints, goal), next(serial), score, child))
    return None


def weld_sweeps(planner, path):
    """Build one fixed spatial sweep for each weld operation."""
    return tuple(planner.sweep(posture) for _, posture in path if posture.weld_point is not None)


@cache
def sweep_bounds(sweep):
    envelopes = []
    for box in sweep.regions:
        extents = tuple(sum(abs(axis[i]) * half for axis, half in zip(box.axes, box.half_sizes))
                        for i in range(3))
        bounds = AABB(tuple(c - h for c, h in zip(box.center, extents)),
                      tuple(c + h for c, h in zip(box.center, extents)))
        envelopes.append((bounds, box))
    return tuple(envelopes)


def sweeps_intersect(left, right):
    starts, boxes = sweep_x_index(right)
    for bounds, box in sweep_bounds(left):
        x0, y0, z0 = bounds.lower
        x1, y1, z1 = bounds.upper
        limit = bisect_right(starts, x1)
        for i in range(limit):
            x_high, y_low, y_high, z_low, z_high, other = boxes[i]
            if x0 <= x_high and y0 <= y_high and y_low <= y1 and z0 <= z_high and z_low <= z1:
                if box.intersects(other):
                    return True
    return False


@cache
def sweep_x_index(sweep):
    ordered = sorted(sweep_bounds(sweep), key=lambda item: item[0].lower[0])
    return (tuple(bounds.lower[0] for bounds, _ in ordered),
            tuple((bounds.upper[0], bounds.lower[1], bounds.upper[1],
                   bounds.lower[2], bounds.upper[2], box) for bounds, box in ordered))


def intersecting_welds(a, b):
    """Compare every cross-robot posture pair without a time filter."""
    return tuple((i, j) for i, left in enumerate(a) for j, right in enumerate(b)
                 if sweeps_intersect(left, right))


def plan_frames(planner, order, path):
    """Replay the selected joint trajectories and reconstruct each local weld action."""
    frames = [(path[0][0][0], 0., "Home", None)]
    for step, (movement, posture) in enumerate(path):
        active = order[step] if step < len(order) else None
        phase = "Transfer" if active is not None else "Return home"
        frames.extend((q, 0., phase, active) for q in movement[1:])
        if active is not None:
            close = planner.close_motion(posture)
            frames.extend((q, i / JAW_STEPS, "Close", active) for i, q in enumerate(close) if i)
            frames.extend([(close[-1], 1., "Weld", active)] * WELD_DWELL_STEPS)
            frames.extend((close[i], i / JAW_STEPS, "Open", active)
                          for i in range(JAW_STEPS - 1, -1, -1))
    frames[-1] = (frames[-1][0], 0., "Home", None)
    return tuple(frames)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--robot", choices=tuple(edge.name for edge in EDGES), default="A")
    parser.add_argument("--pair", action="store_true", help="Compare all fixed weld sweeps of A and D.")
    parser.add_argument("--animate", action="store_true", help="Replay the selected single-robot plan.")
    parser.add_argument("--screenshot", type=Path, help="Save a selected-plan frame to PNG.")
    parser.add_argument("--time", type=float, default=0., help="Start the view at this time in seconds.")
    args = parser.parse_args()
    if not isfinite(args.time) or args.time < 0:
        parser.error("--time must be finite and nonnegative")
    if args.pair:
        if args.animate or args.screenshot:
            parser.error("Replay is available for the single-robot plan.")
        orders = []
        sweeps = []
        for edge in (EDGES[0], EDGES[-1]):
            planner = WeldPointPlanner(edge)
            best = report_plan(planner)
            if best is None:
                return 1
            orders.append(best[0])
            sweeps.append(weld_sweeps(planner, best[-1]))
        hits = intersecting_welds(*sweeps)
        weld_ids = tuple((orders[0][i] + 1, orders[1][j] + 1) for i, j in hits)
        print(f"Intersecting sampled weld sweeps: {len(hits)}/{len(sweeps[0]) * len(sweeps[1])}")
        print("Weld-point pairs (A, D):", weld_ids)
        return int(bool(hits))
    planner = WeldPointPlanner(next(edge for edge in EDGES if edge.name == args.robot))
    best = report_plan(planner)
    if best is None:
        return 1
    if args.animate or args.screenshot:
        order, _, cost, path = best
        frames = plan_frames(planner, order, path)
        animate(args.time, args.screenshot,
                planned=(planner.edge, order, cost, FRAME_INTERVAL, frames))
    return 0


def report_plan(planner):
    counts, results, best = planner.plan()
    print(f"{planner.edge.name}: fixture-clear candidate counts per weld: {counts}", flush=True)
    for order, proxy, cost, _ in results:
        print(f"Order {tuple(i + 1 for i in order)} | TCP proxy {proxy:.4f} m | joint travel {cost:.4f} rad")
    if best is None:
        print("No full posture sequence among the tested orders.")
        return None
    order, _, cost, path = best
    print(f"Selected {tuple(i + 1 for i in order)} | {cost:.4f} rad")
    print("Relative tool twists (degrees):", tuple(round(posture.twist / radians(1)) for _, posture in path[:-1]))
    return best


if __name__ == "__main__":
    raise SystemExit(main())
