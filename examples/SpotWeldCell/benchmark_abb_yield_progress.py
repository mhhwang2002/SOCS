"""Verify planner permissions and report the saved ABB A-yield poses in baseline order."""

from argparse import ArgumentParser
from json import dumps, loads
from pathlib import Path


def measure(solver, progress):
    arm = progress.yielding_robot
    a, b, limits = progress.outbound, progress.passage, progress.limits
    left = solver._sweepers[arm].compute((*a, a[-1]))
    right = solver._sweepers[1-arm].compute(b)
    svh = solver._svh
    gates = []
    for i, j in enumerate(limits):
        if i and j == limits[i-1]:
            continue
        # Independently check each complete permission rectangle.
        if j and svh.query(svh.build(left[i:]), svh.build(right[:j])).intersects:
            raise ValueError("Unsafe prefix")
        gates.append(dict(a_min=i, b_max=j, a_rad=a[i], b_rad=progress.allowed_pose(i)))
    return dict(a_start_rad=a[0], a_park_rad=a[-1], b_start_rad=b[0], b_goal_rad=b[-1],
                b_limit_by_a=limits, gates=gates)


def main():
    from socs.planning import UntimedMultiRobotPlanner
    from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS
    from .untimed_abb_layouts import LAYOUTS, make_layout

    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--segments", type=int, default=100)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.segments < 1:
        parser.error("segments must be positive")
    layout = next(x for x in LAYOUTS if x.name == "mutual_goal_detour")
    source = Path(__file__).with_name("abb_yield_results.json")
    data = next(x for x in loads(source.read_text()) if x["scene"] == layout.name)
    scene, model, start, goal, _ = make_layout(layout)
    planner = UntimedMultiRobotPlanner.from_scene(
        scene, kinematics=model, limits=JOINT_LIMITS*2,
        edge_resolution=.003125, sweep_resolution=.12)
    plan = planner.plan(start, goal, progress_segments=args.segments)
    verified = {c.path: measure(planner.rrt_connect, c.yield_progress)
                for c in plan.candidates if c.strategy == "yield_and_resume"}
    results = []
    for row in data["candidates"]:
        if row["strategy"] != "yield_and_resume":
            continue
        result = verified[tuple(map(tuple, row["path_rad"]))]
        if row["yielding_robot"] == 0:
            results.append(result)
            print([(g["a_min"], g["b_max"]) for g in result["gates"]], flush=True)
    if args.output:
        args.output.write_text(dumps(dict(scene=layout.name, segments=args.segments,
                                          candidates=results), indent=2)+"\n")


if __name__ == "__main__":
    main()
