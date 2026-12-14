"""Measure SpotWeldCell planning deadlines with a moving box."""

from argparse import ArgumentParser
from itertools import combinations, pairwise
from json import dumps
from math import ceil, dist
from pathlib import Path
from statistics import median
from time import perf_counter

from socs.collision_probe import create_collision_probe
from socs.collision_probe.benchmark_mesh import box_item
from socs.planning import BatchedRRTConnect
from socs.planning.rrt_connect import interpolate
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS, SPEED_LIMITS

from .batched_rrt_demo import EDGE_RESOLUTION, _case


BOX_ID = "moving box"
BOX_SIZE = (0.04, 0.04, 0.04)
MOTION_CENTERS = {1: (0.43, 0.10, 0.37), 2: (-0.396, -0.14, 1.029), 4: (-0.351, -0.05, 1.075)}
HALF_TRAVEL = 0.04
PERIOD = 2.0
MOTION_SAMPLE_SECONDS = 0.02
SPEED_FRACTION = 0.25
DEADLINES_MS = (500, 1000)
IDENTITY = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


class DeadlineReached(Exception):
    pass


class DeadlineProbe:
    """Check stationary meshes and the moving box's full swept volume."""

    def __init__(self, stationary, sweep):
        self.stationary = stationary
        self.sweep = sweep
        self.kinematics = stationary.kinematics
        self.deadline = float("inf")

    def check_deadline(self):
        if perf_counter() >= self.deadline:
            raise DeadlineReached

    def check_joint_batch(self, poses, *, accuracy_mode, stop_mode):
        self.check_deadline()
        hits = list(self.stationary.check_joint_batch(poses, accuracy_mode, stop_mode))
        self.check_deadline()
        clear = [index for index, pairs in enumerate(hits) if not pairs]
        if clear:
            sweep_hits = self.sweep.check_joint_batch(
                [poses[index] for index in clear], "leaf_bounding_volumes", stop_mode
            )
            self.check_deadline()
            for index, pairs in zip(clear, sweep_hits, strict=True):
                hits[index] = pairs
        return hits


def _moving_scenes(scene, center):
    links = tuple(link["id"] for robot in scene["robots"] for link in robot["links"])
    sweep_scene = {
        "robots": [{"links": [{key: link[key] for key in ("id", "parent", "box")}
                              for link in robot["links"]]} for robot in scene["robots"]],
        "obstacles": [box_item(BOX_ID, center, (BOX_SIZE[0] + 2 * HALF_TRAVEL, *BOX_SIZE[1:]))],
        "excluded_pairs": list(combinations(links, 2)),
    }
    moving_link = box_item(BOX_ID, (0, 0, 0), BOX_SIZE)
    moving_link["parent"] = None
    timed_scene = {
        **scene,
        "robots": [*scene["robots"], {"links": [moving_link]}],
        "excluded_pairs": [*scene.get("excluded_pairs", ()),
                           *((BOX_ID, item["id"]) for item in scene["obstacles"])],
    }
    fixture_probe = create_collision_probe({
        "robots": [{"links": [dict(sweep_scene["obstacles"][0], parent=None)]}],
        "obstacles": scene["obstacles"],
    })
    if fixture_probe.check({BOX_ID: {"origin": (0, 0, 0), "basis": IDENTITY}}, "leaf_bounding_volumes"):
        raise ValueError("The moving box's swept volume overlaps a stationary obstacle")
    return links, sweep_scene, timed_scene


def _execution_samples(path, delay, speeds):
    # Include the time the robots remain at their start pose while planning.
    wait_steps = max(1, ceil(delay / MOTION_SAMPLE_SECONDS))
    for i in range(wait_steps):
        yield delay * i / wait_steps, path[0]
    time = delay
    for start, end in pairwise(path):
        dq = tuple(abs(b - a) for a, b in zip(start, end, strict=True))
        duration = max(delta / speed for delta, speed in zip(dq, speeds, strict=True)) / SPEED_FRACTION
        steps = max(1, ceil(max(dq) / (EDGE_RESOLUTION / 2)), ceil(duration / MOTION_SAMPLE_SECONDS))
        for i in range(steps):
            yield time + duration * i / steps, interpolate(start, end, i / steps)
        time += duration
    yield time, path[-1]


def _validate_execution(probe, model, links, center, path, delay, phase, robots):
    samples = list(_execution_samples(path, delay, SPEED_LIMITS * robots))
    transforms = model.transforms([pose for _, pose in samples], links)
    for pose, (time, _) in zip(transforms, samples, strict=True):
        fraction = ((time + phase) % PERIOD) / PERIOD
        offset = HALF_TRAVEL * (1 - 4 * abs(fraction - 0.5))
        pose[BOX_ID] = {"origin": (center[0] + offset, *center[1:]), "basis": IDENTITY}
    hits = probe.check_transform_batch(transforms, "triangles", "first_detection")
    return {"warpReplayValid": not any(hits), "executionSamples": len(samples),
            "executionSeconds": samples[-1][0] - delay,
            "firstExecutionCollision": next((
                {"secondsFromRequest": time, "pairs": pairs}
                for (time, _), pairs in zip(samples, hits, strict=True) if pairs
            ), None)}


def _trial(planner, finer, probe, start, goal, seed, cutoff_ms, iterations):
    before = perf_counter()
    probe.deadline = before + cutoff_ms / 1000
    path = ()
    try:
        candidate = planner.solve(start, goal, seed=seed, iterations=iterations, shortcut_path=False)
        valid = all(finer.edges_free(pairwise(candidate)))
        probe.check_deadline()
        status = "returned" if valid else "refinement_collision"
        if valid:
            path = candidate
    except DeadlineReached:
        status = "cutoff"
    except RuntimeError as error:
        if not str(error).startswith("No path found within "):
            raise
        status = "iteration_limit"
    elapsed = perf_counter() - before
    if elapsed * 1000 >= cutoff_ms:
        path, status = (), "cutoff"
    return path, status, elapsed


def compare(robots, seeds, iterations):
    scene, model, start, goal = _case(robots)
    center = MOTION_CENTERS[robots]
    links, sweep_scene, timed_scene = _moving_scenes(scene, center)
    stationary = create_collision_probe(scene, kinematics=model, collision_block_dim=512)
    sweep = create_collision_probe(sweep_scene, kinematics=model, collision_block_dim=512)
    replay_probe = create_collision_probe(timed_scene)
    probe = DeadlineProbe(stationary, sweep)
    settings = {"limits": JOINT_LIMITS * robots, "batch_size": 4, "pose_batch_size": 128}
    planner = BatchedRRTConnect(probe, edge_resolution=EDGE_RESOLUTION, **settings)
    finer = BatchedRRTConnect(probe, edge_resolution=EDGE_RESOLUTION / 2, **settings)
    nominal = [interpolate(start, goal, i / 100) for i in range(101)]
    swept_hits = sweep.check_joint_batch(nominal, "leaf_bounding_volumes", "first_detection")
    stationary_hits = stationary.check_joint_batch(nominal, "triangles", "first_detection")
    if any((swept_hits[0], swept_hits[-1], stationary_hits[0], stationary_hits[-1])):
        raise ValueError(f"{robots}-arm scene has an invalid endpoint")

    trials = []
    for seed in seeds:
        phase = PERIOD * (seed % 10) / 10
        cutoffs = DEADLINES_MS if seed % 2 else DEADLINES_MS[::-1]
        for cutoff_ms in cutoffs:
            path, status, elapsed = _trial(planner, finer, probe, start, goal, seed, cutoff_ms, iterations)
            execution = _validate_execution(replay_probe, model, links, center, path, elapsed, phase, robots) if path else {}
            trials.append({"seed": seed, "phaseSeconds": phase, "cutoffMs": cutoff_ms,
                           "status": status, "ms": elapsed * 1000,
                           "lengthRad": sum(dist(a, b) for a, b in pairwise(path)) if path else None,
                           **execution})

    summary = {}
    for cutoff in DEADLINES_MS:
        group = [trial for trial in trials if trial["cutoffMs"] == cutoff]
        verified = [trial for trial in group if trial.get("warpReplayValid")]
        summary[cutoff] = {
            "attempts": len(group), "returned": sum(trial["status"] == "returned" for trial in group),
            "verified": len(verified), "cutoffs": sum(trial["status"] == "cutoff" for trial in group),
            "medianSuccessMs": median(trial["ms"] for trial in verified) if verified else None,
            "maxSuccessMs": max((trial["ms"] for trial in verified), default=None),
            "medianLengthRad": median(trial["lengthRad"] for trial in verified) if verified else None,
            "maxOverrunMs": max(0, max(trial["ms"] - cutoff for trial in group)),
        }
    return {"scene": scene["id"], "robots": robots, "dof": len(start), "device": stationary.device.name,
            "boxCenterM": center, "boxSizeM": BOX_SIZE, "boxHalfTravelM": HALF_TRAVEL,
            "boxPeriodSeconds": PERIOD, "nominalSamples": len(nominal),
            "nominalSweepHits": sum(map(bool, swept_hits)),
            "nominalSweepOnlyHits": sum(bool(s) and not t for s, t in zip(swept_hits, stationary_hits, strict=True)),
            "batchSize": settings["batch_size"], "poseBatchSize": settings["pose_batch_size"],
            "nearestBackend": planner.nearest_backend, "collisionBlockDim": stationary.collision_block_dim,
            "edgeResolutionRad": EDGE_RESOLUTION, "refinedResolutionRad": EDGE_RESOLUTION / 2,
            "executionStepSeconds": MOTION_SAMPLE_SECONDS, "executionSpeedFraction": SPEED_FRACTION,
            "iterationLimit": iterations, "summary": summary, "trials": trials}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--robots", nargs="+", type=int, choices=(1, 2, 4), default=(1, 2, 4))
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--seeds", type=int, default=10)
    parser.add_argument("--iterations", type=int, default=2500)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if min(args.seeds, args.iterations) < 1:
        parser.error("Use positive counts for seeds and iterations.")

    import warp as wp

    wp.config.log_level = wp.LOG_ERROR
    seeds = range(args.seed, args.seed + args.seeds)
    output = dumps([compare(robots, seeds, args.iterations) for robots in args.robots], indent=2)
    if args.output:
        args.output.write_text(output + "\n", encoding="utf-8")
    else:
        print(output)


if __name__ == "__main__":
    main()
