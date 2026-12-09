"""Replay the five-waypoint path with ABB IRB 120 spec-sheet speed ceilings."""

import argparse
import json
from math import radians

from .six_axis_demo import replay

# ABB 3HAC035960-001, revision W, section 1.8.3.
SPEED_LIMITS_DEG_S = (250, 250, 250, 320, 320, 420)
# Shared demo assumption for ramping and braking, in rad/s².
SIM_ACCELERATION_LIMITS = (5.0,) * 6


def trace(stop_at=None, *, sample_rate=60):
    """Sample exact DEVS events plus the poses between them."""
    robot, events = replay(
        stop_at, speed_limits=tuple(map(radians, SPEED_LIMITS_DEG_S)),
        acceleration_limits=SIM_ACCELERATION_LIMITS,
    )
    frames = []
    for time, event in events:
        phases = robot.joint_phases()

        def capture(t, label):
            angles, speeds = robot.joint_state(t)
            frames.append({
                "time": t,
                "event": label,
                "phase": robot.phase,
                "axes": phases,
                "angles": angles,
                "speeds": speeds,
            })

        capture(time, event)
        if robot.phase not in {"Moving", "Braking"}:
            continue
        end = robot.tNext
        if robot.phase == "Moving" and stop_at is not None:
            end = min(end, stop_at)
        steps = max(1, round((end - time) * sample_rate))
        for step in range(1, steps):
            capture(time + (end - time) * step / steps, "")
    return frames


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Export the sampled motion traces.")
    args = parser.parse_args()
    traces = {"complete": trace(), "stop": trace(2.5)}
    if args.json:
        print(json.dumps(traces, separators=(",", ":")))
    else:
        for mode, frames in traces.items():
            print(mode)
            for frame in frames:
                if frame["event"]:
                    print(f"{frame['time']:.3f} s  {frame['event']:14} {' / '.join(frame['axes'])}")
