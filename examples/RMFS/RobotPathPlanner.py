"""Ordinary controller component: heading-aware A* on compiled straight runs."""
from collections import OrderedDict
from heapq import heappop, heappush
from itertools import count, pairwise
from math import dist, inf

from .planar_geometry import sweep_2d


def _key(value):
    return tuple(map(_key, value)) if isinstance(value, list) else value


def _bounds(a, b):
    return min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1])


def _overlap_length(bounds, regions, padding):
    """Length of a straight run inside the other robot's expanded sweep."""
    axis = 0 if bounds[0] != bounds[1] else 1
    low, high = bounds[2 * axis:2 * axis + 2]
    cross_axis = 1 - axis
    across = bounds[2 * cross_axis]
    intervals = []
    for region in regions:
        cross_low = region.lower[cross_axis] - padding[cross_axis]
        cross_high = region.upper[cross_axis] + padding[cross_axis]
        if cross_low <= across <= cross_high:
            start = max(low, region.lower[axis] - padding[axis])
            end = min(high, region.upper[axis] + padding[axis])
            if start < end:
                intervals.append((start, end))
    length, covered = 0.0, low
    for start, end in sorted(intervals):
        length += max(0.0, end - max(start, covered))
        covered = max(covered, end)
    return length


def _sweep_intervals(regions, axis, across, padding):
    """Merge one sweep's projected occupancy along a fixed roadmap line."""
    cross_axis = 1 - axis
    intervals = sorted((region.lower[axis] - padding[axis], region.upper[axis] + padding[axis])
                       for region in regions
                       if region.lower[cross_axis] - padding[cross_axis] <= across
                       <= region.upper[cross_axis] + padding[cross_axis])
    merged = []
    for start, end in intervals:
        if merged and start <= merged[-1][1]:
            if end > merged[-1][1]:
                merged[-1] = (merged[-1][0], end)
        else:
            merged.append((start, end))
    return merged


class RobotPathPlanner:
    def __init__(self, roadmap, graph):
        self.roadmap = roadmap  # The exact same blackboard used by TrafficManager.
        self.graph = graph
        self.points = {_key(n["id"]): tuple(n["position_m"]) for n in graph["nodes"]}
        self.by_position = {p: k for k, p in self.points.items()}
        self.outgoing = {k: [] for k in self.points}
        self._edges_by_arc = None
        self._clearance = OrderedDict()
        self._traffic = OrderedDict()
        for edge in graph["edges"]:
            source, target = _key(edge["source"]), _key(edge["target"])
            origin, destination = self.points[source], self.points[target]
            bounds = _bounds(origin, destination)
            axis = 0 if bounds[0] != bounds[1] else 1
            low, high = bounds[2 * axis:2 * axis + 2]
            line = axis, bounds[2 * (1 - axis)]
            coordinates = tuple(self.points[_key(key)] for key in edge["path"][1:])
            self.outgoing[source].append((id(edge), target, bounds, line, low, high,
                dist(origin, destination), edge["entry_heading_deg"], edge["exit_heading_deg"],
                edge["travel_time_s"], coordinates))

    def plan(self, robot, assignment, *, blocked_positions=(), loaded=False,
             traffic_routes=(), forbidden_arc=None, clearance_cache=None, distance_only=False):
        """Return a metre-coordinate path to a rack or explicit goal_position.

        This first dispatch mode protects every other start and assigned rack
        endpoint. TrafficManager still controls conflicts between moving paths.
        Each overlapping metre of a moving robot's sweep adds one metre
        of nominal travel time to the route score.

        A forbidden directed arc excludes every compiled run containing it.
        Reuse a clearance cache only within searches with identical static
        obstacles, footprint, and geometry policy.
        """
        start = tuple(self.roadmap.robots[robot]["reported_position"])
        goal = tuple(assignment.get("goal_position", assignment.get("rack_position")))
        if start not in self.by_position or goal not in self.by_position:
            raise ValueError("Robot and destination must be on the supplied roadmap.")
        footprint = self.roadmap.footprints[robot]
        hx, hy = footprint.width/2, footprint.depth/2
        margin = self.roadmap.policy.safety_margin
        # All participants use the configured common envelope in this mode.
        tolerance = self.roadmap.policy.tolerance
        obstacles = frozenset((x-hx-margin, x+hx+margin, y-hy-margin, y+hy+margin)
                              for x, y in blocked_positions)
        if clearance_cache is None:
            # Nearby candidate searches usually share the same static obstacles.
            clearance_key = footprint, self.roadmap.policy, obstacles
            clear_edges = self._clearance.setdefault(clearance_key, {})
            self._clearance.move_to_end(clearance_key)
            if len(self._clearance) > 8:
                self._clearance.popitem(last=False)
        else:
            clear_edges = clearance_cache
        excluded = ()
        if forbidden_arc is not None:
            if self._edges_by_arc is None:
                self._edges_by_arc = {}
                for edge in self.graph["edges"]:
                    for arc in pairwise(map(_key, edge["path"])):
                        self._edges_by_arc.setdefault(arc, set()).add(id(edge))
            excluded = self._edges_by_arc.get(forbidden_arc, ())
        def safe(bounds):
            try:
                return clear_edges[bounds]
            except KeyError:
                left, right, bottom, top = bounds
                x_lo, x_hi = left-hx-margin, right+hx+margin
                y_lo, y_hi = bottom-hy-margin, top+hy+margin
                clear_edges[bounds] = not any(
                    x_lo <= x1 + tolerance and x0 <= x_hi + tolerance
                    and y_lo <= y1 + tolerance and y0 <= y_hi + tolerance
                    for x0, x1, y0, y1 in obstacles)
                return clear_edges[bounds]

        if not safe(_bounds(start, start)) or not safe(_bounds(goal, goal)):
            raise ValueError("No route with clear start and destination.")
        if start == goal:
            return (start,)
        mode = "loaded" if loaded else "empty"
        limits = self.graph["profiles"][mode]
        heuristic_scale = 1. if distance_only else limits["speed"]
        padding = (hx + margin + tolerance, hy + margin + tolerance)
        if not distance_only:
            parts = tuple((part, self.roadmap.footprints[part.path.name])
                          for part in traffic_routes if not part.is_point)
            traffic_key = padding, limits["speed"], self.roadmap.policy, parts
            if traffic_key not in self._traffic:
                sweeps = [sweep_2d(part, shape, self.roadmap.policy).regions for part, shape in parts]
                self._traffic[traffic_key] = sweeps, {}, {}
            traffic_sweeps, sweep_lines, traffic_costs = self._traffic[traffic_key]
            self._traffic.move_to_end(traffic_key)
            if len(self._traffic) > 8:
                self._traffic.popitem(last=False)
        initial = (self.by_position[start], self.roadmap.robots[robot].get("heading_deg"))
        target = self.by_position[goal]
        costs, previous = {initial: 0.0}, {}
        heuristic = {initial[0]: dist(start, goal) / heuristic_scale}
        serial = count()
        queue = [(heuristic[initial[0]], 0.0, next(serial), initial)]
        while queue:
            _, cost, _, state = heappop(queue)
            if cost != costs[state]:
                continue
            vertex, heading = state
            if vertex == target:
                edges = []
                while state != initial:
                    state, edge = previous[state]
                    edges.append(edge)
                path = [start]
                for edge in reversed(edges):
                    path.extend(edge)
                return tuple(path)
            for (edge_id, nxt, bounds, line, low, high, length, direction,
                 exit_heading, travel, coordinates) in self.outgoing[vertex]:
                if excluded and edge_id in excluded:
                    continue
                clear = clear_edges.get(bounds)
                if clear is None:
                    clear = safe(bounds)
                if not clear:
                    continue
                if distance_only:
                    value = cost + length
                else:
                    if bounds not in traffic_costs:
                        if line not in sweep_lines:
                            sweep_lines[line] = [interval for regions in traffic_sweeps
                                                 for interval in _sweep_intervals(regions, *line, padding)]
                        traffic_costs[bounds] = sum(
                            max(0., min(high, end) - max(low, start))
                            for start, end in sweep_lines[line]
                        ) / limits["speed"]
                    turn = 0 if heading is None else abs((direction-heading+180) % 360-180)
                    value = cost + travel[mode] + turn/limits["yaw_rate"] + traffic_costs[bounds]
                successor = (nxt, exit_heading)
                if value < costs.get(successor, inf):
                    costs[successor] = value
                    previous[successor] = (state, coordinates)
                    if nxt not in heuristic:
                        heuristic[nxt] = dist(self.points[nxt], goal) / heuristic_scale
                    heappush(queue, (value+heuristic[nxt],
                                     value, next(serial), successor))
        raise ValueError("No route avoiding the protected endpoints.")
