"""Preview a single-arm workcell for static-obstacle planning."""

import argparse
from math import ceil
from pathlib import Path

from socs.path_geometry import AABB, Sweep
from socs.visual3D.panda_viewer import Panda3DViewer
from socs.visualization.state import VisualStateBuffer

from .cell_geometry import FIXTURE_CENTER, FIXTURE_SIZE, TABLE_CENTER, TABLE_SIZE
from .motion import (
    DURATION, GRASP_TIME, LINK_LENGTH, PART_HEIGHT, PICK, PLACE, RELEASE_TIME,
    SHOULDER, STRAIGHT_KEYFRAMES, TOOL_OFFSET,
    arm_joints, forward_kinematics, part_position, tool_position,
)
from .trajectory import load_trajectory

CAMERA_POSITION = (2.22, -3.30, 2.86)
CAMERA_TARGET = (0, 0, 0.94)

STEEL = (0.24, 0.30, 0.35, 1.0)
ARM = (0.95, 0.60, 0.14, 1.0)
BLUE = (0.13, 0.55, 0.83, 1.0)
GREEN = (0.21, 0.68, 0.44, 1.0)
RED = (0.79, 0.26, 0.21, 1.0)


def populate(viewer):
    from panda3d.core import Point3

    box = viewer.add_box
    box("floor", (0, 0, -0.045), (12, 12, 0.08), (0.79, 0.83, 0.86, 1))
    for index in range(-8, 9):
        coordinate = index / 4
        viewer.add_polyline(((coordinate, -2, 0), (coordinate, 2, 0)), (0.6, 0.66, 0.71, 1), 1)
        viewer.add_polyline(((-2, coordinate, 0), (2, coordinate, 0)), (0.6, 0.66, 0.71, 1), 1)
    table = box("worktable", TABLE_CENTER, TABLE_SIZE, (0.55, 0.64, 0.70, 1))
    for x in (-0.94, 0.94):
        for y in (-0.57, 0.57):
            box("table-leg", (x, y, 0.39), (0.08, 0.08, 0.78), STEEL)

    box("pick-tray", (PICK[0], PICK[1], PICK[2] + 0.012), (0.27, 0.25, 0.024), BLUE)
    part = box("part", (0, 0, 0), (0.14, 0.11, PART_HEIGHT), (0.28, 0.72, 0.98, 1))
    box("place-tray", (PLACE[0], PLACE[1], PLACE[2] + 0.012), (0.27, 0.25, 0.024), GREEN)
    box("place-target", (PLACE[0], PLACE[1], PLACE[2] + 0.026), (0.14, 0.11, 0.004), (0.74, 0.95, 0.79, 1))
    fixture = box("fixed-fixture", FIXTURE_CENTER, FIXTURE_SIZE, RED)
    box("robot-base", (0, 0.40, 0.90), (0.30, 0.29, 0.12), STEEL)
    box("pedestal", (0, 0.40, 1.06), (0.18, 0.18, 0.24), ARM)
    shoulder_node = box("shoulder", SHOULDER, (0.15, 0.15, 0.15), STEEL)
    elbow_node = box("elbow", (0, 0, 0), (0.14, 0.14, 0.14), STEEL)
    links = tuple(
        box(name, (0, 0, 0), (width, LINK_LENGTH, width), ARM)
        for name, width in (("upper-arm", 0.11), ("forearm", 0.085))
    )
    tool_root = part.getParent().attachNewNode("tool")
    box("wrist", (0, 0, TOOL_OFFSET), (0.096, 0.096, 0.096), STEEL, parent=tool_root)
    box("tool-shaft", (0, 0, 0.091), (0.064, 0.064, 0.10), ARM, parent=tool_root)
    box("gripper-palm", (0, 0, 0.042), (0.18, 0.085, 0.036), STEEL, parent=tool_root)
    fingers = tuple(
        box("gripper-finger", (x, 0, 0.005), (0.022, 0.042, 0.064), STEEL, parent=tool_root)
        for x in (-0.11, 0.11)
    )

    # The straight transfer reference runs through the fixed fixture.
    transfer_height = 1.01
    for index in (*range(0, 5), *range(11, 16)):
        start = PICK[0] + (PLACE[0] - PICK[0]) * index / 16
        end = start + 0.052
        viewer.add_polyline(((start, PICK[1], transfer_height), (end, PICK[1], transfer_height)), RED, 3)

    viewer.add_world_text("PICK", (-0.68, -0.60, 0.92), 0.095)
    viewer.add_world_text("PLACE", (0.68, -0.60, 0.92), 0.095)
    viewer.add_world_text("FIXED FIXTURE", (0.0, -0.33, 1.24), 0.080)

    def draw_pose(seconds, straight=False, trajectory=None, carrying=False):
        if trajectory is None:
            tool = tool_position(seconds, STRAIGHT_KEYFRAMES) if straight else tool_position(seconds)
            joints = arm_joints(tool)
            part_center = part_position(seconds, tool)
        else:
            joints = forward_kinematics(*trajectory.at(seconds))
            x, y, z = joints[-1]
            tool = (x, y, z - TOOL_OFFSET)
            part_center = (x, y, tool[2] - PART_HEIGHT / 2) if carrying else part_position(0.0, tool)
        shoulder, elbow, wrist = (Point3(*point) for point in joints)
        elbow_node.setPos(elbow)
        for node, start, end in zip(links, (shoulder, elbow), (elbow, wrist)):
            node.setPos((start + end) * 0.5)
            node.lookAt(end)
        tool_root.setPos(*tool)
        opening = (float(not carrying) if trajectory is not None else
                   min(1.0, max(0.0, GRASP_TIME - seconds, seconds - RELEASE_TIME) / 0.25))
        half_gap = 0.082 + 0.028 * opening
        fingers[0].setX(-half_gap)
        fingers[1].setX(half_gap)
        part.setPos(*part_center)

    return draw_pose, (shoulder_node, elbow_node, *links, tool_root, part), (fixture, table)


def first_overlap(draw_pose, bodies, obstacles, *, straight=False, trajectory=None,
                  carrying=False, sample_hz=120):
    """Check conservative world-space box overlaps at sampled poses."""
    world = obstacles[0].getParent()

    def bounds(node):
        lower, upper = node.getTightBounds(world)
        return AABB(tuple(lower), tuple(upper))

    fixed_bounds = [(node.getName(), bounds(node)) for node in obstacles]
    duration = DURATION if trajectory is None else trajectory.duration
    for sample in range(ceil(duration * sample_hz) + 1):
        seconds = min(sample / sample_hz, duration)
        draw_pose(seconds, straight, trajectory, carrying=carrying)
        overlaps = []
        for body in bodies:
            body_box = bounds(body)
            for name, obstacle_box in fixed_bounds:
                if body_box.intersects(obstacle_box):
                    overlaps.append((body.getName(), name))
        if overlaps:
            return seconds, overlaps
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--screenshot", type=Path, help="Render a PNG and exit.")
    mode.add_argument("--validate", action="store_true", help="Check the lift and straight transfers.")
    mode.add_argument("--sweeps", action="store_true", help="Compute OBB sweeps for the imported trajectory.")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--straight", action="store_true", help="Show the blocked straight transfer.")
    source.add_argument("--trajectory", type=Path, help="Read position-only JointTrajectory JSON.")
    parser.add_argument("--show-sweeps", action="store_true", help="Display the active waypoint sweep.")
    parser.add_argument("--carrying", action="store_true", help="Attach the payload during imported motion.")
    parser.add_argument("--at", type=float, default=0.0, help="Pose time in seconds.")
    args = parser.parse_args()
    try:
        trajectory = load_trajectory(args.trajectory) if args.trajectory else None
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if (args.show_sweeps or args.carrying) and trajectory is None:
        parser.error("--show-sweeps and --carrying require --trajectory.")
    if args.sweeps:
        if trajectory is None:
            parser.error("--sweeps requires --trajectory.")
        from .swept_arm import waypoint_sweeps

        fixture = Sweep(3, (AABB(
            tuple(c - s / 2 for c, s in zip(FIXTURE_CENTER, FIXTURE_SIZE)),
            tuple(c + s / 2 for c, s in zip(FIXTURE_CENTER, FIXTURE_SIZE)),
        ),))
        for index, sweep in enumerate(waypoint_sweeps(trajectory, carrying=True)):
            print(f"{index} -> {index + 1}: {len(sweep.regions)} OBBs, "
                  f"fixture overlap: {sweep.intersects(fixture)}")
        return
    duration = trajectory.duration if trajectory is not None else DURATION

    from panda3d.core import ClockObject, Filename, PNMImage, loadPrcFileData

    loadPrcFileData("", "win-size 1440 900\nmultisamples 4\nframebuffer-multisample 1")
    if args.screenshot or args.validate:
        loadPrcFileData("", "window-type offscreen\naudio-library-name null")

    viewer = Panda3DViewer(VisualStateBuffer(), title="SOCS | Single-arm workcell")
    base = viewer._base
    base.setBackgroundColor(0.88, 0.91, 0.94, 1)
    try:
        draw_pose, bodies, obstacles = populate(viewer)
        if args.validate:
            if trajectory is not None:
                hit = first_overlap(draw_pose, bodies, obstacles, trajectory=trajectory, carrying=args.carrying)
                print(f"Imported trajectory: {hit or 'no sampled overlap'}")
                if hit is not None:
                    raise SystemExit(1)
                return
            lift_hit = first_overlap(draw_pose, bodies, obstacles, straight=False)
            straight_hit = first_overlap(draw_pose, bodies, obstacles, straight=True)
            print(f"Lift transfer: {lift_hit or 'no sampled overlap'}")
            print(f"Straight transfer: {straight_hit or 'no sampled overlap'}")
            if lift_hit is not None or straight_hit is None:
                raise SystemExit(1)
            return
        position = min(max(args.at, 0.0), duration)
        sweep_display = None
        if args.show_sweeps:
            from .sweep_view import add_sweep_display

            sweep_display, toggle_full = add_sweep_display(viewer, trajectory, carrying=True)
            viewer.bind_key("o", toggle_full)
            viewer.add_overlay_text("sweep", "", position=(-1.48, 0.69), scale=0.039)

        def draw(seconds):
            draw_pose(seconds, args.straight, trajectory, carrying=args.show_sweeps or args.carrying)
            if sweep_display is not None:
                index = sweep_display(seconds)
                label = f"Active OBB sweep: {index} to {index + 1}" if index >= 0 else "Sweep released"
                viewer.set_overlay_text("sweep", label)

        draw(position)
        viewer.set_camera(CAMERA_POSITION, CAMERA_TARGET, 47)
        viewer.bind_key("t", lambda: viewer.set_camera((0, -0.001, 4.2), (0, 0, 0.8), 47))
        viewer.bind_key("i", lambda: viewer.set_camera(CAMERA_POSITION, CAMERA_TARGET, 47))
        viewer.add_overlay_text(
            "title", "Single-arm workcell", position=(-1.48, 0.87), scale=0.062
        )
        viewer.add_overlay_text(
            "reference", ("Dark: current subdivision     Faint: full waypoint sweep"
                          if args.show_sweeps else "Red dashes: blocked straight transfer"),
            position=(-1.48, 0.78), scale=0.039,
        )
        viewer.add_overlay_text(
            "views", ("Space  Pause / play      R  Replay      T  Top      I  Isometric"
                      + ("      O  Toggle full sweep" if args.show_sweeps else "")),
            position=(-1.48, -0.90), scale=0.039,
        )
        if args.screenshot:
            base.graphicsEngine.renderFrame()
            base.graphicsEngine.renderFrame()
            image = PNMImage()
            destination = Filename.fromOsSpecific(str(args.screenshot.resolve()))
            if not base.win.getScreenshot(image) or not image.write(destination):
                raise RuntimeError(f"Could not save screenshot to {args.screenshot}")
        else:
            clock = ClockObject.getGlobalClock()
            playing = True

            def toggle_playback():
                nonlocal playing
                playing = not playing

            def replay():
                nonlocal position, playing
                position = 0.0
                playing = True
                draw(position)

            def animate(task):
                nonlocal position, playing
                if playing:
                    position = min(position + clock.getDt(), duration)
                    draw(position)
                    playing = position < duration
                return task.cont

            viewer.bind_key("space", toggle_playback)
            viewer.bind_key("r", replay)
            base.taskMgr.add(animate, "single-arm-playback")
            viewer.run()
    finally:
        base.destroy()


if __name__ == "__main__":
    main()
