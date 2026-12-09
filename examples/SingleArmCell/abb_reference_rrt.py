"""Compare random RRT search with static-path and clearance-wait guidance."""

from dataclasses import dataclass

from socs.planning import TimedNode

from .abb_energy import work
from .abb_space_time import (
    SETTLE, SPACING, motion_duration, plan_cell, replay_plan, scene, simulation,
    solve_leg, try_motion, within_limits,
)
from .abb_triangle import SIM_ACCELERATION_LIMITS, SPEED_LIMITS
from .joint_profile import RAMP, plan_profiles

WAIT_PROBE = .10


@dataclass(frozen=True)
class Metrics:
    makespan: float
    joint_travel: float
    speed_squared: float


def metrics(result):
    frames, _, schedule, _ = result
    travel = workload = 0.0
    for motion in schedule:
        points = motion.command.value[1]
        _, profiles = plan_profiles(points, SPEED_LIMITS, SIM_ACCELERATION_LIMITS)
        for segment in profiles:
            for axis in segment:
                travel += abs(axis.end - axis.start)
                a, c, b = axis.entry_speed, axis.cruise_speed, axis.exit_speed
                ramp = RAMP * axis.duration
                workload += ramp * (a*a + a*c + 2*c*c + c*b + b*b) / 3
                workload += (axis.duration - 2*ramp) * c*c
    return Metrics(frames[-1][0], travel, workload)


def nearby_guides(start, goal):
    """Prefer small upward/folded variations around the reference segment."""
    midpoint = tuple((a + b) / 2 for a, b in zip(start, goal))
    for shoulder, elbow in ((-.16, .16), (-.24, .08), (.12, -.22)):
        q = list(midpoint)
        q[1] += shoulder
        q[2] += elbow
        q[4] -= shoulder + elbow
        pose = tuple(q)
        if within_limits(pose):
            yield pose


def follow_reference(rollout, name, root, reference, *, earliest, moving_until, seed):
    nodes = [root]
    waits = []
    detours = 0
    for index, dest in enumerate(reference):
        source = nodes[-1]
        if source.pose == dest:
            continue
        duration = motion_duration(source.pose, dest) + SETTLE
        depart_after = earliest - duration if index == len(reference) - 1 else source.time
        deadline = max(source.time, moving_until, depart_after)
        held = source
        while True:
            if held.time >= depart_after - 1e-9:
                candidate, _ = try_motion(rollout, name, held, dest, held.time + duration)
                if candidate is not None:
                    if held is not source:
                        waits.append((source.time, held.time))
                        nodes.append(held)
                    nodes.append(candidate)
                    break
            if held.time >= deadline:
                held = None
                break
            # Retry at the first checked instant where the old sweep can be
            # traversed; the waiting pose must stay clear throughout its hold.
            stop = min(deadline, max(held.time + WAIT_PROBE, depart_after))
            held, _ = try_motion(rollout, name, held, held.pose, stop)
            if held is None:
                break
        if held is None:
            plan, _ = solve_leg(
                rollout, name, source, dest, earliest=earliest if index == len(reference) - 1 else source.time,
                seed=seed + index, guided_poses=nearby_guides(source.pose, dest),
            )
            nodes.extend(plan.nodes[1:])
            detours += 1
    return nodes, waits, detours


def plan_reference_cell(spacing=SPACING):
    tasks, check = scene(spacing, trays=True)
    references = {}
    for index, (name, (start, place, home)) in enumerate(tasks.items()):
        _, static_check = scene(spacing, solo=name, trays=True)
        rollout = simulation(tasks, (), static_check)
        root = TimedNode(start, rollout.engine.capture_snapshot())
        outbound, _ = solve_leg(rollout, name, root, place, earliest=0, seed=7 + index)
        placed = outbound.nodes[-1]
        inbound, _ = solve_leg(rollout, name, placed, home, earliest=placed.time, seed=23 + index)
        references[name] = tuple(tuple(node.pose for node in leg.nodes[1:]) for leg in (outbound, inbound))

    schedule, placements, waits = [], [], []
    earliest = finish = 0.0
    detours = 0
    for index, (name, (start, _, _)) in enumerate(tasks.items()):
        rollout = simulation(tasks, schedule, check)
        root = TimedNode(start, rollout.engine.capture_snapshot())
        outward, inward = references[name]
        outbound, out_wait, out_detours = follow_reference(
            rollout, name, root, outward, earliest=earliest, moving_until=finish, seed=101 + index,
        )
        placed = outbound[-1]
        inbound, in_wait, in_detours = follow_reference(
            rollout, name, placed, inward, earliest=placed.time, moving_until=finish, seed=201 + index,
        )
        schedule.extend(node.action for leg in (outbound, inbound) for node in leg[1:]
                        if node.action is not None)
        placements.append((placed.time - SETTLE, f"!{name}_stacked"))
        waits.extend((name, start, end) for start, end in (*out_wait, *in_wait))
        detours += out_detours + in_detours
        earliest = placed.time
        finish = max(finish, inbound[-1].time)
    return replay_plan(tasks, check, schedule, finish), placements, schedule, (waits, detours)


if __name__ == "__main__":
    random = plan_cell(trays=True)
    guided = plan_reference_cell()
    for label, result in (("Random", random), ("Reference + wait", guided)):
        cost = metrics(result)
        energy = work(result)
        print(f"{label}: {cost.makespan:.3f} s, {cost.joint_travel:.3f} rad, "
              f"speed-squared integral {cost.speed_squared:.3f} rad²/s; "
              f"mechanical +{energy.positive_j:.3f}/-{energy.braking_j:.3f} J; "
              f"{energy.electrical_wh():.5f} Wh (no recovery), "
              f"{energy.electrical_wh(recovery=.30):.5f} Wh (30% recovery)", flush=True)
    print("Wait intervals:", guided[-1][0], "Detours:", guided[-1][1])
