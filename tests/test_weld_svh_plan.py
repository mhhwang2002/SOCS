from dataclasses import replace
from types import SimpleNamespace

import pytest

pytest.importorskip("cupy")

from examples.SpotWeldCell.weld_svh_plan import coordinate, split_transfers, orient
from examples.SpotWeldCell.WeldTraffic import Command


def test_motion_conflict_waits_for_completion():
    paths = {r: [SimpleNamespace(duration=3)] for r in "AD"}
    trace = coordinate(paths, {("A",1,"D",1)}, set(), "DA", set())
    assert trace == [("D",0,0,3,[]), ("A",0,3,6,[("D",0)])]
    # Neither arm can start with its neighbour parked at home.
    blocked = {("A",0,"D",1), ("A",1,"D",0)}
    assert coordinate(paths, blocked, set(), "AD", set()) is None


def test_splits_keep_weld_cycles_whole_and_reverse_ticks():
    targets = tuple(((i,),0.) for i in range(122))
    move = Command("A",0,"transfer to 1", targets, targets)
    weld = replace(move,label="weld 1",index=1)
    split = split_transfers({"A":[move,weld]})
    assert sum(c.duration for c in split["A"]) == 242
    assert split["A"][-1].targets == targets
    reverse = orient(split, {"A"})["A"]
    assert reverse[0].label == "weld 1"
    assert all(cmd.label == "return home" for cmd in reverse[1:])
    assert [q for cmd in reverse[1:] for q in cmd.targets[1:]] == list(reversed(targets[:-1]))

def test_saved_weld_plans_match_the_replay_and_dependencies():
    import json
    from pathlib import Path

    for name in ("AD", "ABCD"):
        plan = Path(__file__).parents[1]/"examples"/"SpotWeldCell"/f"weld_svh_{name}.json"
        data = json.loads(plan.read_text(encoding="utf8"))
        tracks = data["tracks_q_rad_closure"]
        assert set(tracks) == set(name)
        jobs = {(j["robot"], j["command"]): j for j in data["schedule"]}
        for job in jobs.values():
            for r, i in job["requires"]:
                assert jobs[r, i]["end_tick"] <= job["start_tick"]
        for r, track in tracks.items():
            assert track[0] == track[-1]
            assert sorted(data["robots"][r]["order"]) == list(range(1,9))
            welds = [j for j in jobs.values() if j["robot"] == r and j["label"].startswith("weld ")]
            assert len(welds) == 8
            for j in welds:
                cycle = track[j["start_tick"]:j["end_tick"]+1]
                assert len(cycle) == 48 and cycle[0] == cycle[-1]
                assert all(q[1] == 1 for q in cycle[16:32])
        html = plan.with_suffix(".html").read_text(encoding="utf8")
        replay = json.loads(html.split("const replay = ",1)[1].split(";\n",1)[0])
        assert [len(s) for s in replay["scenes"]] == [len(t) for t in tracks.values()]
