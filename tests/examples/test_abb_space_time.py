import pytest

from examples.SingleArmCell.abb_space_time import SPACING, plan_cell, scene


def test_abb_space_time_search_replays_three_placements_and_empty_returns():
    tasks, _ = scene(SPACING)
    frames, placements, schedule, stats = plan_cell()

    assert {motion.arm for motion in schedule if motion.time == 0} == {"A", "B", "C"}
    assert len({(motion.arm, motion.time) for motion in schedule}) == len(schedule)
    assert [port for _, port in placements] == ["!A_stacked", "!B_stacked", "!C_stacked"]
    assert [time for time, _ in placements] == sorted(time for time, _ in placements)
    assert not any(frame[3] for frame in frames)
    assert sum(clipped for _, _, clipped, _ in stats) > 0
    for index, (time, _) in enumerate(placements):
        name = "ABC"[index]
        closest = min(frames, key=lambda frame: abs(time - frame[0]))
        assert closest[0] == pytest.approx(time)
        assert closest[1][index] == pytest.approx(tasks[name][1])
        assert frames[-1][1][index] == pytest.approx(tasks[name][2])
    assert frames[-1][2] == ("Idle",) * 3
