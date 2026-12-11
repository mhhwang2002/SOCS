"""Plan three ABB placements and empty-hand returns with DEVS-generated RRT edges."""

from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations
from json import loads
from math import hypot, radians

from socs.devs import CoupledDEVS, DEVSph
from socs.devs.TESEngin import TESEnginBase
from socs.devs.TESBase import PortValue
from socs.planning import DevsRollout, SpaceTimeRRT, TimedNode
from socs.spatial import AABB

from .abb_inspection import PART_OFFSET, PICK_HEIGHT, TRAY_ANGLE, TRAY_RADIUS, tool_down, tray_center
from .abb_stacking import STACK_TABLE_TOP, stack_height
from .abb_triangle import (
    ASSET, SPEED_LIMITS, SIM_ACCELERATION_LIMITS, bases, local_link_boxes, robot_boxes,
)
from .joint_profile import plan_profiles
from .robot_devs import JointRobot

SPACING = .78
CHECK_INTERVAL = .04
SETTLE = .025
JOINT_LIMITS = tuple((radians(lo), radians(hi)) for lo, hi in (
    (-165, 165), (-110, 110), (-110, 70), (-160, 160), (-120, 120), (-400, 400),
))


@dataclass(frozen=True)
class Motion:
    time: float
    arm: str
    command: PortValue


def targets(placement, level):
    """The only three task poses supplied to the planner."""
    home = tool_down(TRAY_ANGLE, TRAY_RADIUS, PICK_HEIGHT + .09)
    place = tool_down(0, hypot(*placement[0][:2]), stack_height(level) + PART_OFFSET - .120)
    return home, place, home


class PlannedCell(CoupledDEVS):
    """Replay committed motion commands while a candidate arm explores."""

    def __init__(self, tasks, schedule):
        super().__init__("Planning cell")
        self.arms = {
            name: JointRobot(name, task[0], SPEED_LIMITS, acceleration_limits=SIM_ACCELERATION_LIMITS)
            for name, task in tasks.items()
        }
        self.add_components(*self.arms.values())
        if not schedule:
            return
        dispatcher = DEVSph("Committed motions")
        self.add_components(dispatcher)
        dispatcher.add_phase("Finished", float("inf"))
        motions = sorted(schedule, key=lambda motion: motion.time)
        for name, arm in self.arms.items():
            dispatcher.add_output_ports(f"!{name}")
            self.add_couple((dispatcher, f"!{name}"), (arm, "?path"))
        for index, motion in enumerate(motions):
            dispatcher.add_phase(str(index), lambda model, t=motion.time: max(0, t - model.tNow),
                                 initial=index == 0)
        for index, motion in enumerate(motions):
            next_phase = str(index + 1) if index + 1 < len(motions) else "Finished"
            dispatcher.add_internal_transition(
                str(index), next_phase, output=PortValue(f"!{motion.arm}", motion.command.value),
            )


def sample_pose(random):
    while True:
        try:
            pose = tool_down(random.uniform(-1.75, .25), random.uniform(.17, .48), random.uniform(.27, .40))
        except ValueError:
            continue
        if within_limits(pose):
            return pose


def within_limits(pose):
    return all(lo <= angle <= hi for angle, (lo, hi) in zip(pose, JOINT_LIMITS, strict=True))


def scene(spacing, *, solo=None, trays=False):
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    placements = bases(spacing)
    joints, boxes = geometry["joints"], local_link_boxes(geometry)
    # The cube's resting face may touch the table. Test penetration below it.
    table = AABB((-.10, -.10, 0), (.10, .10, STACK_TABLE_TOP - .001))
    fixtures = [("stack table", table)]
    if trays:
        for name, placement in zip("ABC", placements, strict=True):
            x, y = tray_center(placement)
            fixtures.append((f"tray {name}", AABB((x - .07, y - .07, .145), (x + .07, y + .07, .174))))

    @lru_cache(maxsize=4096)
    def bounds(index, pose):
        result = []
        for label, box in robot_boxes(placements[index], pose, joints, boxes, payload=True):
            extent = tuple(sum(abs(axis[i]) * size for axis, size in zip(box.axes, box.half_sizes))
                           for i in range(3))
            lower = tuple(center - radius for center, radius in zip(box.center, extent))
            upper = tuple(center + radius for center, radius in zip(box.center, extent))
            result.append((label, box, AABB(lower, upper)))
        return result

    def check(poses):
        indices = range(len(placements)) if solo is None else ("ABC".index(solo),)
        fleet = {index: bounds(index, poses[index]) for index in indices}
        for a, b in combinations(fleet, 2):
            for left, left_box, left_aabb in fleet[a]:
                for right, right_box, right_aabb in fleet[b]:
                    if left_aabb.intersects(right_aabb) and left_box.intersects(right_box):
                        return [(a, left, b, right)]
        for index, parts in fleet.items():
            for label, box, coarse in parts:
                for fixture, obstacle in fixtures:
                    if coarse.intersects(obstacle) and box.intersects(obstacle):
                        return [(index, label, index, fixture)]
        return []

    tasks = {name: targets(placement, level)
             for level, (name, placement) in enumerate(zip("ABC", placements, strict=True))}
    if any(not within_limits(pose) for task in tasks.values() for pose in task):
        raise ValueError("A start, placement or return pose is outside the ABB joint limits.")
    return tasks, check


def simulation(tasks, schedule, check, *, observe=None):
    engine = TESEnginBase(PlannedCell(tasks, schedule))
    engine.bVerbose = False

    def collides(cell, time):
        arms = tuple(cell.arms.values())
        poses = [arm.joint_angles(time) for arm in arms]
        contacts = check(poses)
        if observe is not None:
            observe((time, poses, tuple(arm.phase for arm in arms), contacts))
        return bool(contacts)

    return DevsRollout(engine, collides, sample_interval=CHECK_INTERVAL)


def motion_duration(start, dest):
    return plan_profiles(((0, start), (.08, dest)), SPEED_LIMITS, SIM_ACCELERATION_LIMITS)[0][-1] * 1.01


def try_motion(rollout, name, parent, dest, end_time):
    arm = rollout.engine.model.arms[name]
    command = None
    if parent.pose != dest:
        duration = end_time - parent.time - SETTLE
        command = PortValue("?path", (name, ((0, parent.pose), (duration, dest))))
    result = rollout.extend(parent.snapshot, command, end_time, target=arm)
    if result is None or result.truncated:
        return None, bool(result and result.truncated)
    phase, state = result.snapshot.root_model.children[name].model_state
    if phase != "Idle" or state["angles"] != dest:
        return None, False
    action = Motion(parent.time, name, command) if command is not None else None
    return TimedNode(dest, result.snapshot, parent, action), False


def solve_leg(rollout, name, root, goal, *, earliest, seed, guided_poses=()):
    clips = 0

    def extend(parent, sample, sample_time, horizon):
        nonlocal clips
        delta = tuple(b - a for a, b in zip(parent.pose, sample))
        step = max(map(abs, delta))
        if step == 0:
            dest = parent.pose
            finish = min(horizon, max(parent.time + .10, sample_time))
        else:
            fraction = min(1.0, .72 / step)
            dest = sample if fraction == 1 else tuple(a + fraction * change for a, change in zip(parent.pose, delta))
            duration = max(motion_duration(parent.pose, dest), min(1.5, sample_time - parent.time))
            if dest == goal:
                duration = max(duration, earliest - parent.time)
            finish = parent.time + duration + SETTLE
            if finish > horizon:
                return None
        if finish <= parent.time:
            return None
        node, clipped = try_motion(rollout, name, parent, dest, finish)
        # A clipped mid-motion state needs a braking handoff before a new path.
        clips += clipped
        return node

    planner = SpaceTimeRRT(seed=seed, iterations=600, goal_bias=.48, time_weight=.10)
    plan = planner.solve(root, goal, max(root.time + 10, earliest + 8), sample_pose, extend,
                         earliest_goal=earliest, guided_poses=guided_poses)
    if plan is None:
        raise RuntimeError(f"{name}: no ST-RRT path from {root.time:.3f} s within the search budget.")
    return plan, clips


def plan_cell(spacing=SPACING, *, on_plan=None, trays=False):
    tasks, check = scene(spacing, trays=trays)
    schedule, placements, stats = [], [], []
    earliest = 0.0
    finish = 0.0
    for index, (name, (start, place, home)) in enumerate(tasks.items()):
        rollout = simulation(tasks, schedule, check)
        root = TimedNode(start, rollout.engine.capture_snapshot())
        outbound, clips_out = solve_leg(rollout, name, root, place, earliest=earliest, seed=7 + index)
        placed = outbound.nodes[-1]
        inbound, clips_in = solve_leg(rollout, name, placed, home, earliest=placed.time, seed=23 + index)
        schedule.extend(node.action for leg in (outbound, inbound) for node in leg.nodes[1:]
                        if node.action is not None)
        placements.append((placed.time - SETTLE, f"!{name}_stacked"))
        returned = inbound.nodes[-1].time
        stats.append((name, outbound.attempts + inbound.attempts, clips_out + clips_in, returned))
        if on_plan is not None:
            on_plan(name, placed.time - SETTLE, returned)
        earliest = placed.time
        finish = max(finish, returned)

    frames = replay_plan(tasks, check, schedule, finish)
    return frames, placements, schedule, stats


def replay_plan(tasks, check, schedule, finish):
    frames = []

    def observe(frame):
        if frames and frame[0] == frames[-1][0]:
            frames[-1] = frame
        else:
            frames.append(frame)

    rollout = simulation(tasks, schedule, check, observe=observe)
    result = rollout.extend(rollout.engine.capture_snapshot(), None, finish)
    if result is None or result.truncated:
        raise RuntimeError("Combined ST-RRT schedule failed DEVS replay.")
    for name, (_, _, home) in tasks.items():
        phase, state = result.snapshot.root_model.children[name].model_state
        if phase != "Idle" or state["angles"] != home:
            raise RuntimeError(f"{name}: combined replay did not reach its return pose.")
    return frames


if __name__ == "__main__":
    frames, placements, schedule, stats = plan_cell(
        on_plan=lambda name, placed, returned: print(
            f"{name}: found placement at {placed:.3f}s and return at {returned:.3f}s.", flush=True
        )
    )
    for (time, event), (name, attempts, clips, returned) in zip(placements, stats, strict=True):
        actions = [(round(move.time, 3), round(move.command.value[1][-1][0], 3))
                   for move in schedule if move.arm == name]
        print(f"{event} at {time:.3f}s; {name} home at {returned:.3f}s; "
              f"{attempts} trials, {clips} clipped; (start, duration): {actions}")
