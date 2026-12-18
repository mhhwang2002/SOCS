"""Rank multiple Untimed paths by simulated RMFS translation makespan."""

from argparse import ArgumentParser
from importlib.util import find_spec
from itertools import pairwise
from json import dumps
from math import dist
from pathlib import Path

from socs.robots.mobile.motion import EMPTY, StraightProfile

from .untimed_svh_scenarios import moving_boxes_intersect, plan, scenarios


def execute(path):
    """Simulate stop-to-stop synchronized stages with analytic motion limits.

    The longer motion defines the normalized progress profile of each stage.
    The shorter motion scales that profile by the ratio of the two lengths.
    """
    now = 0.
    finish = [0., 0.]
    stages = []
    for begin, end in pairwise(path):
        if moving_boxes_intersect(begin, end):
            raise ValueError("The synchronized stage has an inter-robot collision.")
        lengths = tuple(dist(a, b) for a, b in zip(begin, end, strict=True))
        length = max(lengths)
        if not length:
            continue
        profile = StraightProfile(length, EMPTY.acceleration, EMPTY.deceleration, EMPTY.speed)
        stop = now + profile.duration
        for robot, moved in enumerate(lengths):
            if moved:
                finish[robot] = stop
        stages.append({"start_s": now, "end_s": stop, "lengths_m": lengths})
        now = stop
    return {"makespan_s": max(finish), "arrival_s": finish, "stages": stages}


def compare(scenario, seeds, iterations):
    candidates = []
    rejected = []
    known = {}
    for seed in seeds:
        try:
            candidate = plan(scenario, seed=seed, iterations=iterations)
        except RuntimeError as error:
            if str(error) != f"No path found within {iterations} RRT iterations.":
                raise
            rejected.append({"seed": seed, "status": "iteration_limit"})
            continue
        key = tuple(tuple(round(value, 6) for point in stage for value in point)
                    for stage in candidate["path"])
        if key in known:
            rejected.append({"seed": seed, "status": "duplicate_path", "same_as_seed": known[key]})
            continue
        known[key] = seed
        candidate["execution"] = execute(candidate["path"])
        candidates.append(candidate)

    ordered = sorted(candidates, key=lambda c: (c["execution"]["makespan_s"], c["seed"]))
    if len(ordered) < 2:
        raise RuntimeError(f"{scenario.name}: the supplied seeds generated fewer than two distinct paths.")
    return {
        "case": scenario.name, "best_seed": ordered[0]["seed"], "candidates": ordered,
        "rejected": rejected,
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=(7, 8, 9, 10, 11))
    parser.add_argument("--iterations", type=int, default=2500)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if len(set(args.seeds)) < 2 or args.iterations < 1:
        parser.error("Supply at least two different seeds and a positive iteration limit.")
    if find_spec("cupy") is None:
        parser.error("CUDA SVH requires CuPy. Run this benchmark from the CUDA Python environment.")
    rows = [compare(scene, args.seeds, args.iterations) for scene in scenarios()]
    if args.output:
        args.output.write_text(dumps({"speed_m_s": EMPTY.speed,
                                      "acceleration_m_s2": EMPTY.acceleration,
                                      "deceleration_m_s2": EMPTY.deceleration,
                                      "scenarios": rows}, indent=2)+"\n", encoding="utf-8")
    for row in rows:
        print(row["case"], "best", row["best_seed"], [
            (c["seed"], round(c["execution"]["makespan_s"], 3), c["edges"])
            for c in row["candidates"]
        ], row["rejected"], flush=True)


if __name__ == "__main__":
    main()
