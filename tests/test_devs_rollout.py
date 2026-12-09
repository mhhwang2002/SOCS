import pytest

from examples.SingleArmCell.abb_rollout import make_rollout
from examples.SingleArmCell.robot_devs import JointRobot
from socs.devs.TESEngin import TESEnginBase
from socs.devs.TESBase import PortValue
from socs.planning import DevsRollout


def test_abb_collision_replays_to_last_clear_sample_without_advancing_parent():
    rollout = make_rollout()
    engine = rollout.engine
    parent = engine.capture_snapshot()

    result = rollout.extend(parent, None, 2)

    assert result.truncated
    assert result.first_collision_time == pytest.approx(1.34)
    assert result.snapshot.t_now == pytest.approx(1.32)
    assert engine.capture_snapshot() == parent
    engine.restore_snapshot(result.snapshot)
    assert not rollout.collides(engine.model, engine.tNow)


@pytest.mark.parametrize(("retry_collision", "expected"), [(False, .5), (True, None)])
def test_replays_original_command_and_discards_prefix_if_retry_collides(retry_collision, expected):
    robot = JointRobot("robot", (0,), (4,), acceleration_limits=(20,))
    engine = TESEnginBase(robot)
    engine.bVerbose = False
    parent = engine.capture_snapshot()
    checks = []
    trial_count = 0

    def collides(model, time):
        nonlocal trial_count
        if time == 0 and model.phase == "Moving":
            trial_count += 1
        checks.append((trial_count, time, model.joint_angles(time)))
        if trial_count == 2 and retry_collision:
            return time >= .25
        return time >= .75

    rollout = DevsRollout(engine, collides, sample_interval=.25)
    result = rollout.extend(parent, PortValue("?path", ("candidate", [(0, (0,)), (1, (1,))])), 1)

    assert trial_count == 2
    assert engine.capture_snapshot() == parent
    if expected is None:
        assert result is None
    else:
        assert result.snapshot.t_now == expected
        first_pose = next(q for trial, t, q in checks if trial == 1 and t == expected)
        repeated_pose = next(q for trial, t, q in checks if trial == 2 and t == expected)
        assert first_pose == repeated_pose
        engine.restore_snapshot(result.snapshot)
        assert robot.joint_angles(engine.tNow) == pytest.approx((.5,))


def test_collision_at_first_probe_discards_parent_as_extension():
    engine = TESEnginBase(JointRobot("robot", (0,), (4,), acceleration_limits=(20,)))
    engine.bVerbose = False
    parent = engine.capture_snapshot()
    rollout = DevsRollout(engine, lambda _, time: time >= .25, sample_interval=.25)
    move = PortValue("?path", ("candidate", [(0, (0,)), (1, (1,))]))

    assert rollout.extend(parent, move, 1) is None
    assert engine.capture_snapshot() == parent
