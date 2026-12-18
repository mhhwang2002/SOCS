"""Construct distinct untimed maneuvers and use RRT-Connect to fill blocked legs."""

from dataclasses import dataclass
from functools import lru_cache
from itertools import pairwise
from math import dist
from random import Random

from ._untimed_waypoints import UntimedWaypoint, compile_waypoints, passage_waypoints
from .rrt_connect import interpolate
from .untimed_multi_robot_rrt_connect import UntimedMultiRobotRRTConnect


def _passage_limits(outbound_steps, passage_steps, blocked):
    """Advance the contiguous prefix only as the remaining outbound sweep shrinks."""
    limits = []
    j = 0
    for i in range(outbound_steps + 1):
        while j < passage_steps and not blocked(i, j):
            j += 1
        limits.append(j)
    return tuple(limits)


def _subdivide(points, segments):
    # Keep every corner, including the intermediate pose of a staged departure.
    result = [points[0]]
    for a, b in pairwise(points):
        result.extend(interpolate(a, b, k / segments) for k in range(1, segments))
        result.append(b)
    return tuple(result)


@dataclass(frozen=True)
class YieldProgress:
    """Inclusive passage waypoint limits indexed by confirmed outbound waypoint.

    Both robots may stop or advance along their respective paths. Resume the
    yielding arm only once both final waypoints have been reached.
    """
    yielding_robot: int
    outbound: tuple
    passage: tuple
    limits: tuple[int, ...]

    def allowed_pose(self, confirmed_index):
        """Return the passing arm's furthest permitted pose without rounding up."""
        if type(confirmed_index) is not int or not 0 <= confirmed_index < len(self.limits):
            raise ValueError("Expected a confirmed outbound waypoint index.")
        return self.passage[self.limits[confirmed_index]]


@dataclass(frozen=True)
class UntimedPathCandidate:
    strategy: str
    path: tuple
    first_robot: int | None = None
    waiting_pose: tuple | None = None
    used_rrt: bool = False
    yield_progress: YieldProgress | None = None
    waypoints: tuple[tuple[UntimedWaypoint, ...], ...] = ()


@dataclass(frozen=True)
class UntimedPlan:
    endpoint_bits: tuple
    candidates: tuple[UntimedPathCandidate, ...]


class UntimedMultiRobotPlanner:
    """Propose and validate different coordination strategies before timing them."""

    def __init__(self, rrt_connect: UntimedMultiRobotRRTConnect):
        self.rrt_connect = rrt_connect

    @classmethod
    def from_scene(cls, scene, **options):
        return cls(UntimedMultiRobotRRTConnect.from_scene(scene, **options))

    def _mixed(self, state, target, robot):
        result = list(state)
        for j in self.rrt_connect.robot_coordinates[robot]:
            result[j] = target[j]
        return tuple(result)

    def _approach(self, start, goal, first, deadline):
        """Find an approach that also leaves the first robot's remaining leg clear."""
        check = self.rrt_connect.edge_free
        lower, upper = 0., 1.
        for _ in range(12):
            mid = (lower + upper)/2
            if check(start, interpolate(start, goal, mid), deadline=deadline):
                lower = mid
            else:
                upper = mid
        # Retreat along the candidate approach if the waiting pose blocks either next leg.
        for step in range(8, 0, -1):
            wait = interpolate(start, goal, lower*step/8)
            lead = self._mixed(wait, goal, first)
            if wait != start and lead != goal and all(self.rrt_connect.edges_free(
                ((start, wait), (wait, lead), (lead, goal)), deadline=deadline
            )):
                return (start, wait, lead, goal)
        return None

    def _connect_stages(self, states, seed, iterations, deadline):
        route = [states[0]]
        used_rrt = False
        for start, goal in pairwise(states):
            if start == goal:
                continue
            if self.rrt_connect.edge_free(start, goal, deadline=deadline):
                route.append(goal)
                continue
            try:
                leg = self.rrt_connect.solve(start, goal, seed=seed, iterations=iterations,
                                             shortcut_path=False, deadline=deadline)
            except RuntimeError as error:
                if not str(error).startswith("No path found within "):
                    raise
                return None
            used_rrt = True
            route.extend(leg[1:])
        return tuple(route), used_rrt

    def _yield_progress(self, path, yielding, segments, deadline, arc):
        rrt = self.rrt_connect
        outbound = _subdivide([rrt._robot_pose(yielding, q) for q in path[:-2]], segments)
        passage = _subdivide([rrt._robot_pose(1-yielding, q) for q in path[-3:-1]], segments)
        rrt._check_deadline(deadline)
        # The last degenerate segment keeps the parked robot in the final suffix.
        sweeper = rrt._sweepers[yielding]
        if arc is None:
            left = sweeper.compute((*outbound, outbound[-1]))
        else:
            samples, errors = arc
            outbound = (_subdivide((outbound[0], samples[0]), segments)[:-1] + samples
                        + _subdivide((samples[-1], outbound[-1]), segments)[1:])
            padding = (0.,)*segments + errors + (0.,)*(segments+1)
            left = sweeper.compute_curved((*outbound, outbound[-1]), padding)
        right = rrt._sweepers[1-yielding].compute(passage)
        svh = rrt._svh

        @lru_cache(maxsize=1)
        def suffix(i):
            return svh.build(left[i:])

        @lru_cache(maxsize=1)
        def edge(j):
            return svh.build(right[j:j+1])

        def blocked(i, j):
            rrt._check_deadline(deadline)
            return svh.query(suffix(i), edge(j)).intersects

        limits = _passage_limits(len(outbound)-1, segments, blocked)
        rrt._check_deadline(deadline)
        if limits[-1] != segments:
            return None
        return YieldProgress(yielding, outbound, passage, limits)

    def plan(self, start, goal, *, seed=7, iterations=2500, deadline=None, progress_segments=100):
        """Return distinct validated coordination candidates and the nominal endpoint bits."""
        if type(progress_segments) is not int or progress_segments < 1:
            raise ValueError("progress_segments must be a positive integer.")
        if type(iterations) is not int or iterations < 1:
            raise ValueError("iterations must be a positive integer.")
        rrt = self.rrt_connect
        start, goal = rrt._configuration(start), rrt._configuration(goal)
        if not all(rrt.edges_free(((start, start), (goal, goal)), deadline=deadline)):
            raise ValueError("The start or goal is in collision.")
        bits = rrt.endpoint_pattern(start, goal, deadline=deadline)
        a_start, a_goal, b_start, b_goal = bits
        legal = (not b_start and not a_goal, not a_start and not b_goal)
        proposals = {}

        def save(strategy, path, robot=None, waiting=None, used_rrt=False):
            if path in proposals:
                return False
            progress = None
            routes, arc = compile_waypoints(rrt, path, strategy, robot, deadline)
            if strategy == "yield_and_resume":
                progress = self._yield_progress(path, 1-robot, progress_segments, deadline, arc)
                if progress is None:
                    return False
                if len(path) == 4:
                    routes = passage_waypoints(progress, rrt._robot_pose(1-robot, goal))
            proposals[path] = UntimedPathCandidate(
                strategy, path, robot, waiting, used_rrt, progress, routes
            )
            return True

        if rrt.edge_free(start, goal, deadline=deadline):
            save("direct", (start, goal) if start != goal else (start,))
        else:
            order = sorted(range(2), key=lambda i: not legal[i])
            try:
                for first in order:
                    if legal[first]:
                        middle = self._mixed(start, goal, first)
                        if middle not in (start, goal) and all(rrt.edges_free(
                            ((start, middle), (middle, goal)), deadline=deadline
                        )):
                            save("start_wait", (start, middle, goal), first,
                                 rrt._robot_pose(1-first, start))
                    approach = self._approach(start, goal, first, deadline)
                    if approach is not None:
                        save("approach_wait", approach, first, rrt._robot_pose(1-first, approach[1]))

                if a_goal and b_goal:
                    for yields in order:
                        guides, poses = [], []
                        for detour, _ in rrt._parking_paths(
                            start, goal, Random(seed), min(24, iterations), deadline, (yields,), guides, direct=True
                        ):
                            # The last three states are park, passage end and goal.
                            park = detour[-3]
                            pose = rrt._robot_pose(yields, park)
                            if any(dist(pose, other) < .1 for other in poses):
                                continue
                            if save("yield_and_resume", detour, 1-yields, pose):
                                poses.append(pose)
                        if not poses and guides:
                            result = self._connect_stages((start, guides[0], goal), seed, iterations, deadline)
                            if result is not None:
                                path, used_rrt = result
                                save("yield_and_replan", path, 1-yields,
                                     rrt._robot_pose(yields, guides[0]), used_rrt)

                if not proposals:
                    result = self._connect_stages((start, goal), seed, iterations, deadline)
                    if result is not None:
                        path, used_rrt = result
                        save("rrt_detour", path, used_rrt=used_rrt)
            except TimeoutError:
                if not proposals:
                    raise
        return UntimedPlan(bits, tuple(proposals.values()))
