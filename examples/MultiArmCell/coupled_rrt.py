"""Plan a joint path for both schematic arms using bidirectional RRT-Connect."""

import argparse
from itertools import combinations
from math import ceil, dist, inf
from random import Random
from time import perf_counter

from socs.devs.CoupledDEVS import CoupledDEVS
from socs.devs.TESEngin import TESEnginBase
from socs.devs.TESBase import PortValue
from socs.spatial import AABB, OBB

from examples.SpotWeldCell.cell_geometry import ARM_OFFSETS, DUAL_OBSTACLES, FIXTURE_CENTER, FIXTURE_SIZE
from examples.SpotWeldCell.moveit_bridge import transfer_endpoints
from examples.SpotWeldCell.swept_arm import segment_sweep
from examples.SpotWeldCell.trajectory import JointTrajectory

from .__main__ import Arm
from .profile_sensor import PROFILE


JOINT_LIMITS = ((-3.14159, 3.14159), (-1.57, 2.2), (-2.65, 0.0))
FOUR_ARM_OFFSETS = {name: -1.30 * i for i, name in enumerate("ABCD")}


def workcell_obstacles(offsets):
    if offsets == ARM_OFFSETS:
        return DUAL_OBSTACLES
    left, right = min(offsets.values()), max(offsets.values())
    return (
        *((f"fixture-{name.lower()}", (x + FIXTURE_CENTER[0], *FIXTURE_CENTER[1:]), FIXTURE_SIZE)
          for name, x in offsets.items()),
        ("worktable", ((left + right) / 2, 0.04, 0.81), (right - left + 1.90, 1.48, 0.06)),
    )


def interpolate(start, end, fraction):
    return tuple(a + fraction * (b - a) for a, b in zip(start, end, strict=True))


def aabb(center, size):
    return AABB(tuple(c - s / 2 for c, s in zip(center, size)),
                tuple(c + s / 2 for c, s in zip(center, size)))


def box_bounds(box):
    sizes = tuple(sum(abs(axis[i]) * half for axis, half in zip(box.axes, box.half_sizes))
                  for i in range(3))
    return AABB(tuple(c - s for c, s in zip(box.center, sizes)),
                tuple(c + s for c, s in zip(box.center, sizes)))


class CellCollision:
    def __init__(self, offsets=ARM_OFFSETS, *, mounts=None, obstacles=None):
        self.mounts = (tuple(((x, 0.40), 1) for x in offsets.values())
                       if mounts is None else tuple(mounts))
        obstacle_specs = workcell_obstacles(offsets) if obstacles is None else obstacles
        self.obstacles = tuple(aabb(center, size) for _, center, size in obstacle_specs)
        bases = tuple(
            (aabb((*base, 0.90), (0.30, 0.29, 0.12)),
             aabb((*base, 1.06), (0.18, 0.18, 0.24)))
            for base, _ in self.mounts
        )
        self.other_bases = tuple(tuple(box for j, base in enumerate(bases) if j != i for box in base)
                                 for i in range(len(bases)))
        self.checks = 0

    def separated(self, start, end):
        """Test conservative swept bounds over the same progress interval."""
        self.checks += 1
        arms = []
        for index, ((x, y), facing) in enumerate(self.mounts):
            first = 3 * index
            sweep = segment_sweep(start[first:first + 3], end[first:first + 3], carrying=True)
            world_boxes = (
                OBB((x + facing * box.center[0], y + facing * (box.center[1] - 0.40), box.center[2]),
                    tuple((facing * a, facing * b, c) for a, b, c in box.axes), box.half_sizes)
                for box in sweep.regions
            )
            boxes = tuple((box, box_bounds(box)) for box in world_boxes)
            if any(bounds.intersects(obstacle) and box.intersects(obstacle)
                   for box, bounds in boxes for obstacle in (*self.obstacles, *self.other_bases[index])):
                return False
            # The upper arm and the tool are nonadjacent. The adjoining
            # link/hinge boxes intentionally overlap at their joints.
            if any(boxes[i][1].intersects(boxes[j][1]) and boxes[i][0].intersects(boxes[j][0])
                   for i in (0, 1) for j in (4, 5)):
                return False
            arms.append(boxes)
        return not any(bounds_a.intersects(bounds_b) and a.intersects(b)
                       for first, second in combinations(arms, 2)
                       for a, bounds_a in first for b, bounds_b in second)

    def edge_free(self, start, end):
        if self.separated(start, end):
            return True
        if max(abs(b - a) for a, b in zip(start, end)) <= 0.025:
            return False
        middle = interpolate(start, end, 0.5)
        return self.edge_free(start, middle) and self.edge_free(middle, end)


class Tree:
    def __init__(self, root):
        self.nodes = [root]
        self.parents = [-1]

    def extend(self, target, edge_free, step):
        index = min(range(len(self.nodes)), key=lambda i: dist(self.nodes[i], target))
        start = self.nodes[index]
        gap = dist(start, target)
        if gap == 0:
            return index, True
        reached = gap <= step
        end = target if reached else interpolate(start, target, step / gap)
        if not edge_free(start, end):
            return None, False
        self.nodes.append(end)
        self.parents.append(index)
        return len(self.nodes) - 1, reached

    def path_to(self, index):
        path = []
        while index != -1:
            path.append(self.nodes[index])
            index = self.parents[index]
        return tuple(reversed(path))


def rrt_connect(start, goal, edge_free, *, seed=7, iterations=2500, step=0.30, limits=None, guides=()):
    if not edge_free(start, start) or not edge_free(goal, goal):
        raise ValueError("The coupled start or goal is in collision.")
    if edge_free(start, goal):
        return start, goal
    rng = Random(seed)
    arm_count = len(start) // len(JOINT_LIMITS) if limits is None else 0
    if limits is None:
        limits = JOINT_LIMITS * arm_count
    start_tree, goal_tree = Tree(start), Tree(goal)
    first, second = start_tree, goal_tree
    for _ in range(iterations):
        if rng.random() < 0.12:
            target = second.nodes[0]
        elif guides and rng.random() < 0.55:
            target = rng.choice(guides)
        elif arm_count > 2 and rng.random() < 0.45:
            # The repeated stations admit coordinated motions. Sample these
            # alongside unrestricted points in the full joint space.
            target = tuple(rng.uniform(lo, hi) for lo, hi in JOINT_LIMITS) * arm_count
        else:
            target = tuple(rng.uniform(lo, hi) for lo, hi in limits)
        index, _ = first.extend(target, edge_free, step)
        if index is not None:
            target = first.nodes[index]
            while True:
                other, connected = second.extend(target, edge_free, step)
                if other is None:
                    break
                if connected:
                    left, right = first.path_to(index), second.path_to(other)
                    if first is goal_tree:
                        left, right = right, left
                    path = left + tuple(reversed(right[:-1]))
                    return shortcut(path, edge_free)
        first, second = second, first
    raise RuntimeError(f"No coupled path found within {iterations} RRT iterations.")


def shortcut(path, edge_free):
    result = [path[0]]
    index = 0
    while index < len(path) - 1:
        following = len(path) - 1
        while following > index + 1 and not edge_free(path[index], path[following]):
            following -= 1
        result.append(path[following])
        index = following
    return tuple(result)


def timed_ticks(path):
    ticks = [0]
    for start, end in zip(path, path[1:]):
        change = max(abs(b - a) for a, b in zip(start, end))
        scale = max(change * PROFILE.peak / 1.5, (change * PROFILE.acceleration / 2.0) ** 0.5)
        duration = max(1, ceil(scale * PROFILE.duration * 1_000_000_000))
        ticks.append(ticks[-1] + duration)
    return tuple(ticks)


def joint_trajectories(path, offsets=ARM_OFFSETS):
    ticks = timed_ticks(path)
    return {name: (JointTrajectory(ticks, tuple(state[3*i:3*i + 3] for state in path)), offset)
            for i, (name, offset) in enumerate(offsets.items())}


class CoupledReplay(CoupledDEVS):
    """Execute both arms against the same segment clock."""

    def __init__(self, durations, names):
        super().__init__("coupled_rrt")
        self.add_input_ports("start")
        self.add_output_ports("passed")
        self.arms = tuple(Arm(name, durations) for name in names)
        for arm in self.arms:
            self.add_child(arm)
            self.add_couples(((self, "start"), (arm, "start")), ((arm, "passed"), (self, "passed")))

    def set_init_total_state(self, t):
        self.trace = [(t, "start", arm.name, 0) for arm in self.arms]
        super().set_init_total_state(t)

    def Delta_y(self, t):
        events = super().Delta_y(t)
        self.trace.extend((t, "passed", *event.value) for event in events)
        return events


def replay(arms):
    trajectory = arms["A"][0]
    durations = tuple((b - a) / 1e9 for a, b in zip(trajectory.nanoseconds, trajectory.nanoseconds[1:]))
    cell = CoupledReplay(durations, arms)
    engine = TESEnginBase(cell)
    engine.bVerbose = False
    engine.XBuffer.append((cell, PortValue("start", None)))
    while cell.tNext < inf or engine.XBuffer:
        engine.execute_one_step()
    return tuple(cell.trace)


def plan_facing(seed=7):
    """Plan two coupled transfers around an incompatible simultaneous goal."""
    from examples.SpotWeldCell.motion import PART_HEIGHT, joint_angles

    from .facing_layout import FIXTURE_CENTER, FIXTURE_SIZE, STATIONS, TABLE_CENTER, TABLE_SIZE, tool_in_arm_frame

    mounts = tuple((base, facing) for base, facing, _, _ in STATIONS.values())
    obstacles = (("fixture", FIXTURE_CENTER, FIXTURE_SIZE), ("table", TABLE_CENTER, TABLE_SIZE))
    collision = CellCollision(mounts=mounts, obstacles=obstacles)
    start = tuple(angle for base, facing, pick, _ in STATIONS.values()
                  for angle in joint_angles(tool_in_arm_frame(base, facing, pick)))
    goal = tuple(angle for base, facing, _, place in STATIONS.values()
                 for angle in joint_angles(tool_in_arm_frame(base, facing, place)))
    simultaneous_goal_valid = collision.separated(goal, goal)
    # A/B/C transfer first with D kept out of the shared work area at the
    # stage boundary. B then retreats while D reaches its drop-off pose.
    first_goal = goal[:9] + start[9:]
    final_goal = goal[:3] + start[3:6] + goal[6:]
    first = rrt_connect(start, first_goal, collision.edge_free, seed=seed)
    collision.obstacles += tuple(aabb((*STATIONS[name][3], 0.898), (0.14, 0.11, PART_HEIGHT))
                                 for name in ("A", "B", "C"))
    second = rrt_connect(first_goal, final_goal, collision.edge_free, seed=seed)
    path = first + second[1:]
    arms = joint_trajectories(path, {name: base[0] for name, (base, *_) in STATIONS.items()})
    return arms, len(first) - 1, simultaneous_goal_valid, collision.checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--robots", type=int, choices=(2, 4), default=4)
    parser.add_argument("--layout", choices=("row", "facing"), default="row")
    parser.add_argument("--animate", action="store_true")
    args = parser.parse_args()
    if args.layout == "facing":
        if args.robots != 4:
            parser.error("The facing layout has four robots.")
        before = perf_counter()
        arms, first_goal, simultaneous_goal_valid, checks = plan_facing(args.seed)
        trace = replay(arms)
        trajectory = arms["A"][0]
        print(f"Simultaneous placement goal: {'clear' if simultaneous_goal_valid else 'blocked'}")
        print(f"Staged coupled RRT: {len(trajectory.positions)} joint states in "
              f"{perf_counter() - before:.3f} s ({checks} interval checks)")
        print(f"First placements: {trajectory.nanoseconds[first_goal] / 1e9:.3f} s")
        print(f"Synchronized execution makespan: {trace[-1][0]:.3f} s")
        if args.animate:
            from .facing_layout import show_layout

            show_layout(plan=(arms, first_goal))
        return
    start, goal = transfer_endpoints()
    offsets = ARM_OFFSETS if args.robots == 2 else FOUR_ARM_OFFSETS
    collision = CellCollision(offsets)
    before = perf_counter()
    path = rrt_connect(start * args.robots, goal * args.robots, collision.edge_free, seed=args.seed)
    print(f"RRT-Connect ({args.robots} arms, {len(path[0])} DOF): "
          f"{len(path)} joint states in {perf_counter() - before:.3f} s "
          f"({collision.checks} interval checks)")
    arms = joint_trajectories(path, offsets)
    trace = replay(arms)
    print(f"Synchronized execution makespan: {trace[-1][0]:.3f} s")
    if args.animate:
        from .viewer import play

        play(None, trace, True, articulated=True, profile_reports=True, arms=arms, coupled_plan=True)


if __name__ == "__main__":
    main()
