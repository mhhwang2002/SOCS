import pytest

from examples.SingleArmCell.abb_yield_order import demo, demo_sweep_overlaps, end_time


def test_both_yield_directions_replay_and_the_faster_direction_wins():
    collision, trials, selected = demo()
    assert collision[-1][0] == pytest.approx(5.76)
    assert {(trial.waiting_arm, trial.passing_arm) for trial in trials} == {("A", "B"), ("B", "A")}
    assert selected.waiting_arm == "B"
    assert selected.makespan == min(trial.makespan for trial in trials)
    for trial in trials:
        passing, = (command for command in trial.schedule if command.arm == trial.passing_arm)
        assert trial.resumed_at > end_time(passing)
        assert all(not frame[3] for frame in trial.frames)
        index = "ABC".index(trial.waiting_arm)
        hold = [frame for frame in trial.frames if trial.stopped_at <= frame[0] < trial.resumed_at]
        assert hold
        assert all(frame[1][index] == trial.setback_pose and frame[2][index] == "Idle" for frame in hold)
        assert demo_sweep_overlaps(trial) == (True, False)
