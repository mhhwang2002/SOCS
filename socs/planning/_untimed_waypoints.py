"""Compile validated compound paths into per-arm motion and completion events."""

from dataclasses import dataclass, field, replace
from math import ceil, dist

from ..robots.serial_arm.rounded_path import _corner


@dataclass(frozen=True)
class MotionCompleted:
    """Plan-local signal. Scope it to the execution instance when dispatching."""
    robot: int
    waypoint: int


@dataclass(frozen=True)
class UntimedWaypoint:
    pose: tuple
    rounding: int = 0
    wait_for: MotionCompleted | None = None
    emit: MotionCompleted | None = None
    wait: bool = field(init=False)

    def __post_init__(self):
        if self.rounding not in (0, 5) or (self.wait_for is not None and self.rounding):
            raise ValueError("Use 0% at waits and 0% or 5% elsewhere.")
        object.__setattr__(self, "wait", self.wait_for is not None)


def _wait(routes, robot, index, peer_index):
    """Emit upon arrival, before checking any local wait on departure."""
    peer = 1-robot
    signal = MotionCompleted(peer, peer_index)
    routes[peer][peer_index] = replace(routes[peer][peer_index], emit=signal)
    routes[robot][index] = replace(routes[robot][index], rounding=0, wait_for=signal)


def passage_waypoints(progress, goal):
    """Use just the initial safe prefix and the first full release, not every grid cell."""
    arm = progress.yielding_robot
    other = 1-arm
    a, b = progress.outbound, progress.passage
    prefix = progress.limits[0]
    release = progress.limits.index(len(b)-1)
    routes = [[], []]
    routes[arm] = [UntimedWaypoint(a[0])]
    if 0 < release < len(a)-1:
        routes[arm].append(UntimedWaypoint(a[release], rounding=5))
    routes[arm].extend((UntimedWaypoint(a[-1]), UntimedWaypoint(goal)))
    routes[other] = [UntimedWaypoint(b[0])]
    if prefix < len(b)-1:
        if prefix:
            routes[other].append(UntimedWaypoint(b[prefix]))
        _wait(routes, other, len(routes[other])-1, 1)
    routes[other].append(UntimedWaypoint(b[-1]))
    _wait(routes, arm, len(routes[arm])-2, len(routes[other])-1)
    return tuple(map(tuple, routes))


def _fillet(rrt, robot, points, fixed, deadline):
    """Validate a 5% fillet while the other arm holds its configuration."""
    a, q, b = points
    lengths = dist(a, q), dist(q, b)
    directions = [tuple((y-x)/length for x, y in zip(left, right))
                  for left, right, length in ((a, q, lengths[0]), (q, b, lengths[1]))]
    try:
        arc, _ = _corner(q, *directions, 5, 1, min(lengths)/2)
    except ValueError:  # A reversal requires a physical stop.
        return False, None
    if arc is None:
        return True, None
    sweeper = rrt._sweepers[robot]
    if not hasattr(sweeper, "compute_curved"):
        return False, None
    n = max(8, ceil(2*arc.half_length/rrt.edge_resolution))
    step = 2*arc.half_length/n
    samples = tuple(tuple(arc.sample(j, i*step-arc.half_length)[0] for j in range(len(q)))
                    for i in range(n+1))
    # Linear interpolation error <= max curvature * step^2 / 8.
    errors = (step**2/(8*arc.radius),)*n
    states = []
    for pose in samples:
        state = list(fixed)
        for j, value in zip(rrt.robot_coordinates[robot], pose):
            state[j] = value
        states.append(tuple(state))
    rrt._check_deadline(deadline)
    if not all(rrt.edges_free(zip(states, states[1:]), deadline=deadline)):
        return False, None
    tree = rrt._svh.build(sweeper.compute_curved(samples, errors))
    peer = rrt._robot_pose(1-robot, fixed)
    hit = rrt._svh.query(tree, rrt._fixed_tree(1-robot, peer, peer)).intersects
    rrt._check_deadline(deadline)
    return (False, None) if hit else (True, (samples, errors))


def compile_waypoints(rrt, path, strategy, first, deadline):
    """Collapse holds, then attach dependencies to departures, never to arrivals."""
    poses = [[rrt._robot_pose(i, state) for state in path] for i in range(2)]
    moves = [[k for k in range(1, len(path)) if p[k] != p[k-1]] for p in poses]
    routes = [[UntimedWaypoint(p[0])] +
              [UntimedWaypoint(p[k]) for k in steps]
              for p, steps in zip(poses, moves)]
    outbound_arc = None
    for robot, steps in enumerate(moves):
        peer = 1-robot
        previous = 0
        for index, end in enumerate(steps):
            # A peer moving during the last leg or during a hold must finish
            # before this departure unless we can prove independent passage.
            completed = sum(k < end for k in moves[peer])
            if completed and moves[peer][completed-1] >= previous:
                independent = False
                if strategy == "approach_wait" and robot == first and index == 1:
                    # Straight continuation while the peer is still approaching.
                    independent = rrt.edge_free(path[0], path[end], deadline=deadline)
                if independent:
                    routes[robot][index] = replace(routes[robot][index], rounding=5)
                else:
                    _wait(routes, robot, index, completed)
            elif index and end not in moves[peer]:
                points = [p.pose for p in routes[robot][index-1:index+2]]
                ok, arc = _fillet(rrt, robot, points, path[previous], deadline)
                if ok:
                    routes[robot][index] = replace(routes[robot][index], rounding=5)
                    if strategy == "yield_and_resume":
                        outbound_arc = arc
            previous = end
    return tuple(map(tuple, routes)), outbound_arc
