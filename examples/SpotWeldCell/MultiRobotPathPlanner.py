"""Plan multi-robot detours in joint configuration space for the weld cell."""

from dataclasses import dataclass, replace
from functools import cache
from itertools import accumulate, pairwise, product
from math import ceil, dist
from random import Random

from socs.spatial import Sweep
from socs.spatial.polyhedral_sweep import sweeps_may_intersect

from ..MultiArmCell.coupled_rrt import rrt_connect
from .ClearWeldPlan import transfer_samples
from .WeldPointPlanner import FRAME_INTERVAL, TRANSFER_STEPS, motion_cost, sweeps_intersect
from .WeldSweptGeometry import WeldPolyhedralSweeper
from .abb_reference_rrt import nearby_guides
from .abb_space_time import JOINT_LIMITS
from .door_weld import pose_boxes


WIDTH = len(JOINT_LIMITS)


@dataclass(frozen=True)
class CoordinatedPath:
    poses: tuple
    barriers: tuple[int, ...] = ()


def split(joints):
    return joints[:WIDTH], joints[WIDTH:]


def minimum_ticks(start, end):
    return max(1, ceil(max(abs(a - b) for a, b in zip(start, end)) / FRAME_INTERVAL))


class CoupledSweepingRRT:
    """Grow independently safe stages along an RRT via-point proposal."""

    def __init__(self, clear_pose, segment_sweep):
        self.clear_pose = clear_pose
        self.segment_sweep = segment_sweep
        self.stages = cache(self.refine)

    def can_extend(self, start, end):
        return self.stages(start, end) is not None

    def edge_free(self, start, end):
        # Fixture screening retains the original link/fixture checks. The
        # inter-robot test below covers the continuous interpolated segment.
        for joints in transfer_samples(start, end, .01):
            for robot, q in enumerate(split(joints)):
                clear, _ = self.clear_pose(robot, q)
                if not clear:
                    return False
        parts = ([], [])
        for a, b in pairwise(transfer_samples(start, end, .025)):
            for robot, (source, goal) in enumerate(zip(split(a), split(b), strict=True)):
                parts[robot].extend(self.segment_sweep(robot, source, goal))
        return not sweeps_may_intersect(*(tuple(dict.fromkeys(p)) for p in parts))

    def refine(self, start, end, depth=0):
        if self.edge_free(start, end):
            return (end,)
        if depth == 6:
            return None
        midpoint = tuple((a + b) / 2 for a, b in zip(start, end))
        left = self.refine(start, midpoint, depth + 1)
        if left is None:
            return None
        right = self.refine(midpoint, end, depth + 1)
        return (*left, *right) if right is not None else None

    def plan(self, proposal):
        poses = [proposal[0]]
        barriers = []
        for source, goal in pairwise(proposal):
            stages = self.stages(source, goal)
            if stages is None:
                return None
            for end in stages:
                positions = transfer_samples(poses[-1], end, FRAME_INTERVAL)
                poses.extend(positions[1:])
                barriers.append(len(poses) - 1)
        return CoordinatedPath(tuple(poses), tuple(barriers[:-1]))


@dataclass(frozen=True)
class TimedNode:
    tick: int
    joints: tuple


class CoupledTimedRRT:
    """Expand RRT via-point proposals into time-indexed, asynchronous joint edges."""

    def __init__(self, clear_pair):
        self.clear_pair = clear_pair
        self.stages = cache(self.schedule)

    def can_extend(self, start, end):
        return self.stages(start, end) is not None

    def edge(self, source, destination, dwell):
        starts = split(source.joints)
        goals = split(destination)
        lengths = tuple(minimum_ticks(a, b) for a, b in zip(starts, goals))
        duration = max(length + wait for length, wait in zip(lengths, dwell))

        def at(tick):
            arms = []
            for start, goal, length, wait in zip(starts, goals, lengths, dwell):
                fraction = max(0., min(1., (tick - wait) / length))
                arms.extend(start if fraction == 0 else goal if fraction == 1 else
                            tuple(a + (b - a) * fraction for a, b in zip(start, goal)))
            return tuple(arms)

        if not all(self.clear_pair(at(i / 4)) for i in range(duration * 4 + 1)):
            return None
        return tuple(TimedNode(source.tick + i, at(i)) for i in range(1, duration + 1))

    def schedule(self, start, end):
        # Both directions are tried because RRT-Connect grows its goal tree
        # backward. With static obstacles, reversing a valid schedule is valid.
        synchronized = transfer_samples(start, end, FRAME_INTERVAL)
        if all(self.clear_pair(q) for a, b in pairwise(synchronized)
               for q in transfer_samples(a, b, FRAME_INTERVAL / 4)):
            # Common-rate duration is the speed-limit lower bound for this edge.
            return synchronized
        trials = []
        for reverse, a, b in ((False, start, end), (True, end, start)):
            for delay in ((0, 0), (0, 3), (3, 0), (0, 8), (8, 0)):
                edge = self.edge(TimedNode(0, a), b, delay)
                if edge is not None:
                    poses = (a, *(node.joints for node in edge))
                    result = poses[::-1] if reverse else poses
                    if len(result) == len(synchronized):
                        return result
                    trials.append(result)
        return min(trials, key=len) if trials else None

    def plan(self, proposal):
        nodes = [TimedNode(0, proposal[0])]
        for source, goal in pairwise(proposal):
            schedule = self.stages(source, goal)
            if schedule is None:
                return None
            tick = nodes[-1].tick
            nodes.extend(TimedNode(tick + i, pose) for i, pose in enumerate(schedule[1:], 1))
        return CoordinatedPath(tuple(node.joints for node in nodes))

    def search(self, proposal, guides, *, seed, iterations=16):
        """Seed a forward space-time tree and sample alternative timed arrivals."""
        best = self.plan(proposal)
        if best is None:
            return None
        rng = Random(seed)
        goal = proposal[-1]
        tree = [TimedNode(0, proposal[0])]
        # Seed at the geometry waypoints and retain each node's actual time and
        # backtrace. A later sample can branch from any feasible timed prefix.
        prefixes = [(proposal[0],)]
        for source, target in pairwise(proposal):
            edge = self.stages(source, target)
            prefix = (*prefixes[-1], *edge[1:])
            prefixes.append(prefix)
            tree.append(TimedNode(len(prefix) - 1, target))
        for _ in range(iterations):
            horizon = len(best.poses) - 1
            sampled_tick = rng.randrange(1, horizon + 1)
            target = rng.choice(guides) if guides and rng.random() < .75 else tuple(
                rng.uniform(low, high) for low, high in JOINT_LIMITS * 2)
            eligible = ((i, node) for i, node in enumerate(tree) if node.tick < sampled_tick)
            parent, node = min(eligible, key=lambda item: dist(item[1].joints, target)
                               + FRAME_INTERVAL * (sampled_tick - item[1].tick))
            separation = dist(node.joints, target)
            ratio = min(1., .45 / separation) if separation else 1.
            endpoint = tuple(a + (b - a) * ratio for a, b in zip(node.joints, target))
            if node.tick + minimum_ticks(node.joints, endpoint) + minimum_ticks(endpoint, goal) >= horizon:
                continue
            edge = self.stages(node.joints, endpoint)
            if edge is None:
                continue
            arrival = node.tick + len(edge) - 1
            # A later arrival can be reached by holding the known-safe parent pose.
            hold = max(0, sampled_tick - arrival)
            if arrival + hold + minimum_ticks(endpoint, goal) >= horizon:
                continue
            prefix = (*prefixes[parent], *((node.joints,) * hold), *edge[1:])
            tree.append(TimedNode(len(prefix) - 1, endpoint))
            prefixes.append(prefix)
            finish = self.stages(endpoint, goal)
            if finish is not None and len(prefix) + len(finish) - 1 < len(best.poses):
                best = CoordinatedPath((*prefix, *finish[1:]))
        return best


def timed_transfer(movement):
    # Use a nominal 60-tick minimum and a 1 rad/s per-axis angular speed cap.
    ticks = tuple(accumulate((0, *(max(1, ceil(max(abs(a - b) for a, b in zip(left, right))
                                                / FRAME_INTERVAL))
                                    for left, right in pairwise(movement)))))
    if ticks[-1] < TRANSFER_STEPS:
        ticks = tuple(round(t * TRANSFER_STEPS / ticks[-1]) for t in ticks)
    poses = [movement[0]]
    for left, right, (start, end) in zip(movement, movement[1:], pairwise(ticks)):
        poses.extend(tuple(a + (b - a) * (i / (end - start)) for a, b in zip(left, right))
                     for i in range(1, end - start))
        poses.append(right)
    return poses


def occupancy(arm, joints, closure):
    return Sweep(3, tuple(box for _, box in pose_boxes(arm.edge, joints, closure, arm.joints, arm.links)))


def avoid_parked(arm, command, parked):
    fixture = WeldPolyhedralSweeper(arm, parked=parked)

    def edge_free(start, end):
        samples = transfer_samples(start, end, .01)
        return all(fixture.fixture_clear(a, b) for a, b in pairwise(samples))

    try:
        detour = rrt_connect(command.targets[0][0], command.targets[-1][0], edge_free, limits=JOINT_LIMITS)
    except (ValueError, RuntimeError):
        return None
    targets = tuple((joints, 0.) for joints in timed_transfer(detour))
    frames = tuple(occupancy(arm, joints, closure) for joints, closure in targets)
    return replace(command, frames=frames, targets=targets)


def reference_guides(commands):
    """Sample paired via poses along and near the two blocked reference paths."""
    guides = []
    for fraction in (.25, .5, .75):
        poses = tuple(command.targets[round(fraction * command.duration)][0] for command in commands)
        variations = tuple(tuple(nearby_guides(pose, pose)) for pose in poses)
        guides.extend(a + d for a, d in product((poses[0], *variations[0]), (poses[1], *variations[1])))
    return tuple(dict.fromkeys(guides))


def avoid_together(arms, commands, can_resume, *, method="sweeping", parked=()):
    """Search several reference-guided joint detours and rank feasible rejoins."""
    welds = tuple(index for index, command in enumerate(commands) if command.label.startswith("weld "))
    if len(welds) > 1 or (welds and (not parked or method != "sweeping")):
        return None
    width = len(JOINT_LIMITS)
    sweepers = tuple(WeldPolyhedralSweeper(arm, parked=parked) for arm in arms)

    def split(joints):
        return joints[:width], joints[width:]

    @cache
    def clear_pose(robot, joints):
        arm = arms[robot]
        return arm.clear(joints, 0., "Transfer"), occupancy(arm, joints, 0.)

    @cache
    def clear_pair(joints):
        a, d = split(joints)
        a_clear, a_boxes = clear_pose(0, a)
        d_clear, d_boxes = clear_pose(1, d)
        return a_clear and d_clear and not sweeps_intersect(a_boxes, d_boxes)

    def fixture_edge(start, end):
        return all(sweeper.fixture_clear(a, b)
                   for sweeper, a, b in zip(sweepers, split(start), split(end), strict=True))

    def edge_free(start, end):
        samples = transfer_samples(start, end, .01)
        return all(map(clear_pair, samples)) and all(fixture_edge(a, b) for a, b in pairwise(samples))

    start = commands[0].targets[0][0] + commands[1].targets[0][0]
    goal = commands[0].targets[-1][0] + commands[1].targets[-1][0]
    if welds:
        welder = welds[0]
        other = 1 - welder
        fixed = sweepers[other].segment(split(goal)[other], split(goal)[other])
        weld = commands[welder]
        if weld.targets[0] != weld.targets[-1]:
            return None
        for (a, jaw_a), (b, jaw_b) in pairwise(weld.targets):
            if (not sweepers[welder].fixture_clear(a, b, jaw_a, jaw_b, welding=True)
                    or sweeps_may_intersect(sweepers[welder].segment(a, b, jaw_a, jaw_b), fixed)):
                return None
    guides = reference_guides(commands)
    candidates = []
    if method == "sweeping":
        planner = CoupledSweepingRRT(clear_pose, lambda i, a, b: sweepers[i].segment(a, b))

        def extend(a, b):
            return edge_free(a, b) and planner.can_extend(a, b)
    elif method == "timed":
        planner = CoupledTimedRRT(clear_pair)

        def extend(a, b):
            return fixture_edge(a, b) and planner.can_extend(a, b)
    else:
        raise ValueError(f"Unknown coupled path planner: {method}")
    for seed in (7, 11, 19):
        try:
            detour = rrt_connect(start, goal, extend, limits=JOINT_LIMITS * 2,
                                 step=.45, seed=seed, guides=guides)
        except ValueError:
            return None
        except RuntimeError:
            continue
        if method == "timed":
            schedule = planner.search(detour, guides, seed=seed)
        else:
            schedule = planner.plan(detour)
        if schedule is None:
            continue
        synchronized = schedule.poses
        if any(not fixture_edge(a, b) or not all(map(clear_pair, transfer_samples(a, b, .005)))
               for a, b in pairwise(synchronized)):
            continue
        replacements = []
        barriers = schedule.barriers
        if welds:
            barriers = (*barriers, len(synchronized) - 1)
        for index, (arm, command, joints) in enumerate(zip(
                arms, commands, zip(*map(split, synchronized)), strict=True)):
            targets = tuple((pose, 0.) for pose in joints)
            if welds:
                targets += (weld.targets[1:] if index == welder else (targets[-1],) * weld.duration)
            frames = tuple(occupancy(arm, pose, closure) for pose, closure in targets)
            replacements.append(replace(command, frames=frames, targets=targets,
                                        barriers=barriers))
        pair = tuple(replacements)
        if can_resume(pair):
            candidates.append((pair[0].duration, motion_cost(synchronized), pair))
    return min(candidates, key=lambda item: item[:2])[2] if candidates else None


class MultiRobotPathPlanner:
    """Generate replacement transfer commands without modifying the traffic queue."""

    def __init__(self, geometry, method="sweeping"):
        self.geometry = geometry
        self.method = method

    def single(self, command, parked):
        if command.label.startswith("weld "):
            return None  # Keep the original weld and gun motion.
        arm, _ = self.geometry[command.robot]
        return avoid_parked(arm, command, parked)

    def paired(self, commands, can_resume, parked=()):
        arms = tuple(self.geometry[command.robot][0] for command in commands)
        return avoid_together(arms, commands, can_resume, method=self.method, parked=parked)
