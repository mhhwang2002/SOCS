"""Replay a timed joint path using the reusable serial-arm model."""

from socs.devs.TESBase import PortValue
from socs.robots.serial_arm import JointRobot


def main():
    from argparse import ArgumentParser
    from pathlib import Path

    from .trajectory import JOINT_NAMES, load_trajectory

    parser = ArgumentParser(description="Replay a timed joint path in the DEVSph robot.")
    parser.add_argument("trajectory", nargs="?", type=Path,
                        default=Path(__file__).with_name("transfer_trajectory.json"))
    parser.add_argument("--stop-at", type=float, help="Stop at this simulation time in seconds.")
    args = parser.parse_args()
    trajectory = load_trajectory(args.trajectory)
    robot = JointRobot("robot", trajectory.positions[0], (1.0,) * len(JOINT_NAMES))
    points = tuple(zip((tick / 1e9 for tick in trajectory.nanoseconds), trajectory.positions))
    robot.set_init_total_state(0)
    robot.Delta_x(PortValue("?path", (args.trajectory.stem, points)), 0)
    if args.stop_at is not None and not 0 <= args.stop_at <= robot._variable.times[-1]:
        parser.error("--stop-at must fall within the retimed trajectory.")

    def record(time, label, angles):
        pose = "  ".join(f"{angle:10.4f}" for angle in angles)
        print(f"{time:7.3f}  {label:14} {pose}  {', '.join(robot.joint_phases())}")

    print("Time (s)  Event          " + "  ".join(JOINT_NAMES) + " (rad)")
    record(0, "?path", robot.joint_angles(0))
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
