"""Schedule fixed ABB yield paths on a millisecond grid without changing the motions."""

from argparse import ArgumentParser
from json import dumps, loads
from math import ceil
from pathlib import Path

def earliest_tick(outbound, passage, clear):
    """Test offsets in order. A previously blocked tick can reject another offset."""
    witness = 0
    for delay in range(outbound):
        count = max(outbound, delay + passage) - delay
        if witness < count and not clear(delay, witness, witness + 1):
            continue
        stack = [(0, count)]
        while stack:
            lo, hi = stack.pop()
            if clear(delay, lo, hi):
                continue
            if hi - lo == 1:
                witness = lo
                break
            mid = (lo + hi) // 2
            stack.extend(((mid, hi), (lo, mid)))
        else:
            return delay
    return None


def schedule(solver, verifier, row, tick):
    from .benchmark_untimed_abb_paths import stage_profile
    from socs.planning.rrt_connect import interpolate
    start, park, passed, goal = path = row["path_rad"]
    arm = row["yielding_robot"]
    out, cross, back = [stage_profile(a, b) for a, b in zip(path, path[1:])]
    n, m = ceil(out.duration/tick), ceil(cross.duration/tick)

    def pose(robot, a, b, profile, t):
        return solver._robot_pose(robot, interpolate(a, b, profile.distance_at(t)))

    # Pad each trajectory with its stationary endpoint for the other arm's tail.
    def bounds(robot, a, b, profile, length):
        points = [pose(robot, a, b, profile, i*tick) for i in range(length+1)]
        return solver._sweepers[robot].compute(points)

    left = bounds(arm, start, park, out, n+m)
    right = bounds(1-arm, park, passed, cross, max(n, m))
    svh = solver._svh

    def clear(delay, lo, hi):
        # Group time slices for pruning only. Refine every hit to synchronized slices.
        a = svh.build(left[delay+lo:delay+hi])
        b = svh.build(right[lo:hi])
        return not svh.query(a, b).intersects

    if not all(solver.edges_free(zip(path, path[1:]))):
        raise ValueError("Saved serial path failed revalidation")
    offset = earliest_tick(n, m, clear)
    delay = out.duration if offset is None else offset*tick
    resume = max(out.duration, delay+cross.duration)
    finish = resume+back.duration

    def state(t):
        if t >= resume:
            return interpolate(passed, goal, back.distance_at(t-resume))
        q = list(interpolate(start, park, out.distance_at(t)))
        other = interpolate(park, passed, cross.distance_at(t-delay))
        for j in solver.robot_coordinates[1-arm]:
            q[j] = other[j]
        return tuple(q)

    # Independent synchronized mesh check, including exact phase boundaries.
    times = {i*.0005 for i in range(ceil(finish/.0005))}
    times.update((delay, out.duration, delay+cross.duration, resume, finish))
    if any(verifier.check_joint_batch([state(t) for t in sorted(times)])):
        raise ValueError("Timed mesh verification failed")
    return dict(yielding_robot=arm, waiting_pose=row["waiting_pose"],
                baseline_pass_s=row["pass_start_s"], pass_s=delay,
                earlier_s=row["pass_start_s"]-delay, resume_s=resume,
                baseline_finish_s=row["makespan_s"], finish_s=finish,
                saved_s=row["makespan_s"]-finish)


def main():
    from .untimed_abb_layouts import LAYOUTS, make_layout
    from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS
    from socs.planning import UntimedMultiRobotRRTConnect
    from socs.collision_probe import CudaCollisionProbe
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--tick-ms", type=int, default=1)
    args = parser.parse_args()
    if args.tick_ms < 1:
        parser.error("tick-ms must be positive")
    source = Path(__file__).with_name("abb_yield_results.json")
    layout = next(x for x in LAYOUTS if x.name == "mutual_goal_detour")
    data = next(x for x in loads(source.read_text()) if x["scene"] == layout.name)
    scene, model, *_ = make_layout(layout)
    solver = UntimedMultiRobotRRTConnect.from_scene(
        scene, kinematics=model, limits=JOINT_LIMITS*2,
        edge_resolution=.003125, sweep_resolution=.12)
    verifier = CudaCollisionProbe(scene, kinematics=model)
    results = []
    for candidate in data["candidates"]:
        if candidate["strategy"] == "yield_and_resume":
            record = schedule(solver, verifier, candidate, args.tick_ms/1000)
            results.append(record)
            print(record, flush=True)
    if args.output:
        args.output.write_text(dumps(dict(scene=layout.name, tick_ms=args.tick_ms,
                                          candidates=results), indent=2)+"\n")


if __name__ == "__main__":
    main()
