import pytest

from examples.SingleArmCell.abb_energy import work
from examples.SingleArmCell.abb_reference_rrt import metrics, plan_reference_cell
from examples.SingleArmCell.abb_pass_through import approve_a_junction
from examples.SingleArmCell.abb_space_time import plan_cell


def test_same_scene_comparison_measures_waiting_and_estimated_drive_energy():
    random = plan_cell(trays=True)
    guided = plan_reference_cell()
    frames, placements, _, (waits, detours) = guided

    assert [port for _, port in placements] == ["!A_stacked", "!B_stacked", "!C_stacked"]
    assert not any(frame[3] for frame in frames)
    assert {name: end - start for name, start, end in waits} == pytest.approx({"B": 1, "C": 2})
    assert detours == 0
    assert metrics(guided).makespan < metrics(random).makespan
    assert metrics(guided).joint_travel < metrics(random).joint_travel

    random_work, guided_work = work(random), work(guided)
    assert guided_work.electrical_wh() < random_work.electrical_wh()
    assert 0 < guided_work.electrical_wh(recovery=.30) < guided_work.electrical_wh()
    assert work(guided, step=.01).positive_j == pytest.approx(guided_work.positive_j, rel=.01)


def test_first_a_stop_can_be_removed_without_changing_the_other_arms_or_task_timing():
    base = plan_reference_cell()
    proposed, decision = approve_a_junction(base)
    frames, placements, schedule, _ = proposed

    assert decision.kind == "skipped" and decision.nominal_speed > 0
    assert len(schedule) == len(base[2]) - 1
    assert [move for move in schedule if move.arm != "A"] == [
        move for move in base[2] if move.arm != "A"
    ]
    assert placements == base[1]
    assert frames[-1][0] == base[0][-1][0]
    assert not any(frame[3] for frame in frames)
