"""Try one non-stop approach junction in the reference-planned ABB cell."""

from dataclasses import dataclass
from math import hypot, isclose

from socs.devs.TESBase import PortValue

from .abb_reference_rrt import plan_reference_cell
from .abb_space_time import SETTLE, SPACING, Motion, scene, simulation
from .abb_triangle import SIM_ACCELERATION_LIMITS, SPEED_LIMITS
from .joint_profile import plan_profiles


@dataclass(frozen=True)
class JunctionDecision:
    time: float
    kind: str
    nominal_speed: float


def approve_a_junction(result, spacing=SPACING):
    """Approve a shortcut or a blended path at A's first generated approach point."""
    frames, placements, schedule, stats = result
    finish = frames[-1][0]
    a_place = {event: time for time, event in placements}["!A_stacked"]
    approach = [move for move in schedule if move.arm == "A" and move.time < a_place]
    if len(approach) < 2:
        return result, None
    first, second = approach[:2]
    command_id, points = first.command.value
    arrive = first.time + points[-1][0]
    if not isclose(second.time, arrive + SETTLE, rel_tol=0, abs_tol=1e-9):
        return result, JunctionDecision(arrive, "kept stop", 0.0)
    tail = second.command.value[1]
    end = second.time + tail[-1][0]
    if end > a_place + 1e-9 or points[-1][1] != tail[0][1]:
        return result, JunctionDecision(arrive, "kept stop", 0.0)
    start_point = points[0]
    join_point = (arrive - first.time, points[-1][1])
    end_point = (end - first.time, tail[-1][1])
    tasks, check = scene(spacing, trays=True)

    for kind, waypoints in (
        ("skipped", (start_point, end_point)),
        ("passed", (start_point, join_point, end_point)),
    ):
        times, profiles = plan_profiles(waypoints, SPEED_LIMITS, SIM_ACCELERATION_LIMITS)
        if not isclose(times[-1], end_point[0], rel_tol=0, abs_tol=1e-9):
            continue
        speed = hypot(*(axis.at(join_point[0])[1] for axis in profiles[0]))
        if speed <= 1e-9:
            continue
        joined = Motion(first.time, first.arm, PortValue("?path", (command_id, waypoints)))
        proposed = [joined if move is first else move for move in schedule if move is not second]
        trial_frames = []

        def observe(frame):
            if trial_frames and frame[0] == trial_frames[-1][0]:
                trial_frames[-1] = frame
            else:
                trial_frames.append(frame)

        rollout = simulation(tasks, proposed, check, observe=observe)
        replay = rollout.extend(rollout.engine.capture_snapshot(), None, finish)
        if replay is None or replay.truncated:
            continue
        if any(trial_frames[-1][1][index] != home
               for index, (_, _, home) in enumerate(tasks.values())):
            continue
        placements_match = all(
            any(isclose(time, expected_time, rel_tol=0, abs_tol=1e-9) and poses[index] == place
                for time, poses, _, _ in trial_frames)
            for index, ((expected_time, _), (_, place, _)) in enumerate(zip(placements, tasks.values(), strict=True))
        )
        if placements_match:
            return (trial_frames, placements, proposed, stats), JunctionDecision(arrive, kind, speed)
    return result, JunctionDecision(arrive, "kept stop", 0.0)


if __name__ == "__main__":
    result, decision = approve_a_junction(plan_reference_cell())
    print(decision)
    print(f"Final return: {result[0][-1][0]:.3f} s")
