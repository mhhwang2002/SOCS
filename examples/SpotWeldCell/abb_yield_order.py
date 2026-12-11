"""Compare both ways to yield at a sampled two-arm collision."""

from dataclasses import dataclass
from json import loads

from socs.devs.TESBase import PortValue
from socs.spatial import Sweep

from .abb_inspection import inspection_path
from .abb_space_time import SETTLE, Motion, SPACING, scene, simulation
from .abb_triangle import (
    ASSET, SIM_ACCELERATION_LIMITS, SPEED_LIMITS, bases, local_link_boxes, motion_sweeps, robot_boxes,
)
from .joint_profile import plan_profiles


def timed_points(motion):
    points = motion.command.value[1]
    times, _ = plan_profiles(points, SPEED_LIMITS, SIM_ACCELERATION_LIMITS)
    return tuple((t, point[1]) for t, point in zip(times, points, strict=True))


def end_time(motion):
    return motion.time + timed_points(motion)[-1][0]


@dataclass(frozen=True)
class YieldTrial:
    waiting_arm: str
    passing_arm: str
    setback_time: float
    setback_pose: tuple
    stopped_at: float
    resumed_at: float
    makespan: float
    schedule: tuple[Motion, ...]
    frames: tuple


def inspect_schedule(tasks, check, schedule):
    """Use DEVS to record synchronized samples through the first collision."""
    frames = []

    def observe(frame):
        if frames and frames[-1][3]:
            return  # Retain the first trial, even when DevsRollout replays its prefix.
        if frames and frame[0] == frames[-1][0]:
            frames[-1] = frame
        else:
            frames.append(frame)

    rollout = simulation(tasks, schedule, check, observe=observe)
    finish = max(map(end_time, schedule)) + SETTLE
    result = rollout.extend(rollout.engine.capture_snapshot(), None, finish)
    if result is not None and not result.truncated:
        for index, (_, _, goal) in enumerate(tasks.values()):
            if frames[-1][1][index] != goal or frames[-1][2][index] != "Idle":
                raise RuntimeError("A command was missed or an arm did not return.")
        return tuple(frames), finish
    return tuple(frames), None


def split_and_delay(schedule, original, other, time, pose):
    """Replace one command by a stopping prefix, a hold, and a resumed suffix."""
    points = timed_points(original)
    offset = time - original.time
    before = tuple(point for point in points if point[0] < offset)
    after = tuple((t - offset, q) for t, q in points if t > offset)
    command_id = original.command.value[0]

    def move(start, path):
        return Motion(start, original.arm, PortValue("?path", (command_id, path)))

    prefix = (move(original.time, (*before, (offset, pose))),) if before else ()
    stopped_at = end_time(prefix[0]) if prefix else original.time
    resumed_at = max(stopped_at, end_time(other)) + SETTLE
    suffix = move(resumed_at, ((0, pose), *after))
    delta = end_time(suffix) - end_time(original)
    changed = []
    for motion in schedule:
        if motion is original:
            changed.extend((*prefix, suffix))
        elif motion.arm == original.arm and motion.time > original.time:
            changed.append(Motion(motion.time + delta, motion.arm, motion.command))
        else:
            changed.append(motion)
    return tuple(changed), stopped_at, resumed_at


def compare_orders(tasks, check, schedule, *, setback_samples=3):
    """Try both passing orders for the first conflict in the supplied schedule."""
    if type(setback_samples) is not int or setback_samples < 1:
        raise ValueError("Setback must be a positive number of samples.")
    frames, finish = inspect_schedule(tasks, check, schedule)
    if finish is not None:
        return frames, (), None
    time, _, _, hits = frames[-1]
    pair = next(((a, b) for a, _, b, _ in hits if a != b), None)
    if pair is None:
        return frames, (), None
    names = tuple(tasks)
    moving = {
        name: next((motion for motion in schedule
                    if motion.arm == name and motion.time <= time < end_time(motion)), None)
        for name in (names[index] for index in pair)
    }
    if any(command is None for command in moving.values()):
        return frames, (), None
    trials = []
    for yielding, passing in (pair, pair[::-1]):
        wait_arm, priority_arm = names[yielding], names[passing]
        wait_command, priority_command = moving[wait_arm], moving[priority_arm]
        samples = [(t, poses[yielding]) for t, poses, _, overlaps in frames[:-1]
                   if not overlaps and t > wait_command.time]
        # Step back farther if the hold itself blocks the passing arm.
        candidates = samples[:-setback_samples + 1] if setback_samples > 1 else samples
        start_pose = wait_command.command.value[1][0][1]
        for point_time, pose in (*reversed(candidates), (wait_command.time, start_pose)):
            proposal, stop, resume = split_and_delay(schedule, wait_command, priority_command, point_time, pose)
            if stop >= time:
                continue
            trial_frames, makespan = inspect_schedule(tasks, check, proposal)
            if makespan is not None:
                trials.append(YieldTrial(wait_arm, priority_arm, point_time, pose,
                                         stop, resume, makespan - SETTLE, proposal, trial_frames))
                break
    winner = min(trials, key=lambda trial: trial.makespan) if trials else None
    return frames, tuple(trials), winner


def demo():
    """Create a shared-station conflict with distinct arm launch times."""
    _, check = scene(SPACING, trays=True)
    paths = {name: inspection_path(base) for name, base in zip("ABC", bases(SPACING), strict=True)}
    tasks = {name: (path[0][1], path[5][1], path[-1][1]) for name, path in paths.items()}
    schedule = tuple(Motion(start, name, PortValue("?path", (name, paths[name])))
                     for name, start in (("A", 0.0), ("B", .80)))
    return compare_orders(tasks, check, schedule)


def demo_sweep_overlaps(trial):
    """Check hold-vs-passing and resumed-vs-parked space in the demo layout."""
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    joints = geometry["joints"]
    parts = local_link_boxes(geometry)
    mounts = dict(zip("ABC", bases(SPACING), strict=True))
    passing, = (motion for motion in trial.schedule if motion.arm == trial.passing_arm)
    resumed = next(motion for motion in trial.schedule
                   if motion.arm == trial.waiting_arm and motion.time == trial.resumed_at)

    def occupancy(arm, pose):
        return Sweep(3, tuple(box for _, box in robot_boxes(
            mounts[arm], pose, joints, parts, payload=True,
        )))

    def overlaps(motion, start, occupied):
        points = timed_points(motion)
        remaining = (
            sweep for index, sweep in enumerate(
                motion_sweeps(mounts[motion.arm], points, joints, parts, payload=True, oriented=True)
            ) if motion.time + points[index + 1][0] > start
        )
        return any(sweep.intersects(occupied) for sweep in remaining)

    held = occupancy(trial.waiting_arm, trial.setback_pose)
    parked = occupancy(trial.passing_arm, timed_points(passing)[-1][1])
    return overlaps(passing, trial.stopped_at, held), overlaps(resumed, trial.resumed_at, parked)


if __name__ == "__main__":
    first, trials, winner = demo()
    print(f"First conflict at {first[-1][0]:.3f} s: {first[-1][3]}")
    for trial in trials:
        print(f"{trial.waiting_arm} yields to {trial.passing_arm}: "
              f"setback {trial.setback_time:.3f} s, hold {trial.stopped_at:.3f}–{trial.resumed_at:.3f} s, "
              f"makespan {trial.makespan:.3f} s")
        during, after = demo_sweep_overlaps(trial)
        print(f"  Conservative sweep overlaps: hold={during}, resumed={after}")
    print(f"Selected: {winner.waiting_arm} yields" if winner else "No feasible yielding order.")
