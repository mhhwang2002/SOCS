"""Measure four CUDA BVH bounds across four robot layouts."""

from argparse import ArgumentParser
from csv import DictWriter
from itertools import product
from json import dumps
from math import radians
from pathlib import Path
from statistics import median
from time import perf_counter

from socs.collision_probe import BVH_BOUNDS, create_collision_probe

from .cuda_layouts import ROBOT_TITLES, make_layout


def pose_batch(model, display, witnesses, arm_count):
    if witnesses:
        return (display, *witnesses)
    stride = len(model.joint_names) // arm_count
    batch = []
    for degrees in (0, -24, -12, 12, 24):
        angles = list(display)
        for arm in range(arm_count):
            angles[arm * stride] += radians(degrees if arm < arm_count // 2 else -degrees)
        batch.append(tuple(angles))
    return tuple(batch)


def measure(robot, arm_count, rounds):
    scene, model, display, witnesses = make_layout(robot, arm_count)
    poses = pose_batch(model, display, witnesses, arm_count)
    rows = []
    for bounds in BVH_BOUNDS:
        probe = create_collision_probe(scene, kinematics=model, bvh_bounds=bounds)
        expected = probe.check_joint_batch(poses)
        samples = []
        for _ in range(rounds):
            start = perf_counter()
            hits = probe.check_joint_batch(poses)
            samples.append((perf_counter() - start) * 1000)
            if hits != expected:
                raise RuntimeError(f"Unstable results: {scene['id']}, {bounds}")
        rows.append({
            "layout": scene["id"], "robot": ROBOT_TITLES[robot], "arms": arm_count,
            "bounds": bounds, "poses": len(poses), "rounds": rounds,
            "median_batch_ms": median(samples), "colliding_poses": sum(map(bool, expected)),
            "returned_pairs": sum(map(len, expected)),
            "device": probe.device.name, "samples_ms": samples, "pairs_by_pose": expected,
        })
        print(f"{scene['id']} / {bounds}: complete", flush=True)
    reference = next(r for r in rows if r["bounds"] == "aabb")
    for row in rows:
        row["matches_aabb"] = row["pairs_by_pose"] == reference["pairs_by_pose"]
    return rows


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=15)
    parser.add_argument("--output", type=Path, required=True, help="JSON output path. A table is written beside it.")
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    rows = []
    for robot, count in product(ROBOT_TITLES, (1, 10)):
        rows.extend(measure(robot, count, args.rounds))
        args.output.write_text(dumps(rows, indent=2) + "\n", encoding="utf-8")
    columns = [key for key in rows[0] if key not in ("samples_ms", "pairs_by_pose")]
    with args.output.with_suffix(".csv").open("w", encoding="utf-8", newline="") as output:
        writer = DictWriter(output, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
