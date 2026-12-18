"""Replay a timed joint path using the reusable serial-arm model."""

from socs.devs.TESBase import PortValue
from socs.robots.serial_arm import JointRobot, MotionPlanner


def main():
    from argparse import ArgumentParser
    from pathlib import Path

    from .trajectory import JOINT_NAMES, load_trajectory

    parser = ArgumentParser(description="Replay a timed joint path in the DEVSph robot.")
    parser.add_argument("trajectory", nargs="?", type=Path,
                        default=Path(__file__).with_name("transfer_trajectory.json"))
    parser.add_argument("--stop-at", type=float, help="Stop at this simulation time in seconds.")
    blend = parser.add_mutually_exclusive_group()
    blend.add_argument("--radius", type=float, nargs="+",
                        help="Joint-space radians, shared or per interior point. Zero stops.")
    blend.add_argument("--rounding", type=float, nargs="+",
                       help="Percent per corner or shared. 100 trims half the shorter edge.")
    args = parser.parse_args()
    trajectory = load_trajectory(args.trajectory)
    robot = JointRobot("robot", trajectory.positions[0], (1.0,) * len(JOINT_NAMES))
    points = tuple(zip((tick / 1e9 for tick in trajectory.nanoseconds), trajectory.positions))
    planner = MotionPlanner(robot.speed_limits, robot.acceleration_limits)
    robot.set_init_total_state(0)
    def unpack(values):
        return values[0] if values and len(values) == 1 else values

    try:
        motion = planner.path(points, unpack(args.radius), rounding=unpack(args.rounding))
        robot.Delta_x(PortValue("?trajectory", (args.trajectory.stem, motion)), 0)
    except ValueError as error:
        parser.error(str(error))
    if args.stop_at is not None and not 0 <= args.stop_at <= motion.duration:
        parser.error("--stop-at must fall within the retimed trajectory.")

    def record(time, label, angles):
        pose = "  ".join(f"{angle:10.4f}" for angle in angles)
        phases = motion.joint_phases(time) if robot.phase == "Moving" else robot.joint_phases()
        print(f"{time:7.3f}  {label:14} {pose}  {', '.join(phases)}")

    print("Time (s)  Event          " + "  ".join(JOINT_NAMES) + " (rad)")
    record(0, "?trajectory", robot.joint_angles(0))
    while robot.phase in {"Moving", "Braking"}:
        start = robot.tNow
        end = robot.tNext
        stop = robot.phase == "Moving" and args.stop_at is not None and args.stop_at <= end
        if stop:
            end = args.stop_at
        if end > start:
            midpoint = (start + end) / 2
            record(midpoint, "sample", robot.joint_angles(midpoint))
        if stop:
            robot.Delta_x(PortValue("?stop"), end)
            record(end, "?stop", robot.joint_angles(end))
            continue
        segment = robot._variable.segment
        output = robot.Delta_y(end)
        event = "waypoint" if segment != robot._variable.segment else "axis boundary"
        record(end, output.port if output else event, robot.joint_angles(end))


if __name__ == "__main__":
    main()
