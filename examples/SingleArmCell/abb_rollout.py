"""Demonstrate DEVS rollback to the last clear node in the tight ABB cell."""

from json import loads

from socs.devs.TESEngin import TESEnginBase
from socs.planning import DevsRollout

from .abb_triangle import ASSET, TriangleCell, arm_collision_query, bases, local_link_boxes


def make_rollout(spacing=.70, sample_interval=.02, *, observe=None):
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    contacts = arm_collision_query(bases(spacing), geometry["joints"], local_link_boxes(geometry))
    engine = TESEnginBase(TriangleCell())
    engine.bVerbose = False

    def collides(cell, time):
        poses = [robot.joint_angles(time) for robot in cell.robots]
        hits = contacts(poses)
        if observe is not None:
            observe((time, poses, tuple(robot.phase for robot in cell.robots), hits))
        return bool(hits)

    return DevsRollout(engine, collides, sample_interval=sample_interval)


def replay_attempts(spacing=.70):
    """Capture the actual checked poses for the first attempt and any retry."""
    attempts = [[]]

    def observe(frame):
        current = attempts[-1]
        if current and frame[0] < current[-1][0]:
            current = []
            attempts.append(current)
        if current and frame[0] == current[-1][0]:
            current[-1] = frame
        else:
            current.append(frame)

    rollout = make_rollout(spacing, observe=observe)
    result = rollout.extend(rollout.engine.capture_snapshot(), None, 2.0)
    return attempts, result


if __name__ == "__main__":
    rollout = make_rollout()
    branch = rollout.extend(rollout.engine.capture_snapshot(), None, 2.0)
    if branch is None:
        print("No collision-free prefix was accepted.")
    elif branch.truncated:
        print(f"Collision at {branch.first_collision_time:.3f} s; "
              f"replayed and accepted the node at {branch.snapshot.t_now:.3f} s.")
    else:
        print(f"Accepted the full rollout through {branch.snapshot.t_now:.3f} s.")
