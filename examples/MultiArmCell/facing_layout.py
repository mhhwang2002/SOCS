"""Preview a four-arm workcell with two opposing rows and an offset fixture."""

import argparse
from bisect import bisect_right
from pathlib import Path

from socs.visual3D.panda_viewer import Panda3DViewer
from socs.visualization.state import VisualStateBuffer

from examples.SingleArmCell.motion import LINK_LENGTH, PART_HEIGHT, TOOL_OFFSET, arm_joints, forward_kinematics

from .viewer import COLORS


TABLE_CENTER = (0.0, 0.0, 0.81)
TABLE_SIZE = (3.65, 2.25, 0.06)
FIXTURE_CENTER = (0.37, 0.02, 1.035)
FIXTURE_SIZE = (0.38, 0.48, 0.39)
TOOL_HEIGHT = 1.10

# Base position, facing sign, pickup and drop-off positions in world coordinates.
STATIONS = {
    "A": ((-0.80, 0.82), 1, (-1.27, 0.43), (-0.16, 0.21)),
    "B": ((0.80, 0.82), 1, (1.30, 0.43), (0.82, -0.08)),
    "C": ((-0.80, -0.82), -1, (-1.16, -0.45), (-0.48, 0.15)),
    "D": ((0.80, -0.82), -1, (1.17, -0.43), (0.72, 0.32)),
}


def tool_in_arm_frame(base, facing, xy):
    return ((xy[0] - base[0]) * facing, 0.40 + (xy[1] - base[1]) * facing, TOOL_HEIGHT)


def scene(viewer, *, moving=False):
    from panda3d.core import Point3

    add_box = viewer.add_box
    add_box("floor", (0, 0, -0.045), (8, 8, 0.08), (0.79, 0.83, 0.86, 1))
    add_box("worktable", TABLE_CENTER, TABLE_SIZE, (0.58, 0.67, 0.72, 1))
    steel = (0.24, 0.30, 0.35, 1)
    for x in (-1.66, 1.66):
        for y in (-0.96, 0.96):
            add_box("leg", (x, y, 0.39), (0.10, 0.10, 0.78), steel)
    add_box("offset-fixture", FIXTURE_CENTER, FIXTURE_SIZE, (0.83, 0.26, 0.21, 1))
    viewer.add_world_text("OFFSET FIXTURE", (0.37, 0.02, 1.29), 0.084)

    rigs = {}
    for name, (base, facing, pickup, dropoff) in STATIONS.items():
        bx, by = base
        color = COLORS[name]
        shoulder, elbow, wrist = (
            Point3(bx + facing * x, by + facing * (y - 0.40), z)
            for x, y, z in arm_joints(tool_in_arm_frame(base, facing, pickup))
        )
        add_box(f"{name}-base", (*base, 0.90), (0.30, 0.29, 0.12), steel)
        add_box(f"{name}-pedestal", (*base, 1.06), (0.18, 0.18, 0.24), color)
        add_box(f"{name}-shoulder", shoulder, (0.15, 0.15, 0.15), steel)
        elbow_node = add_box(f"{name}-elbow", elbow, (0.14, 0.14, 0.14), steel)
        links = []
        for first, last, width in ((shoulder, elbow, 0.11), (elbow, wrist, 0.085)):
            node = add_box(f"{name}-link", (first + last) * 0.5, (width, LINK_LENGTH, width), color)
            node.lookAt(last)
            links.append(node)
        tool = elbow_node.getParent().attachNewNode(f"{name}-tool")
        tool.setPos(wrist)
        add_box(f"{name}-wrist", (0, 0, 0), (0.096, 0.096, 0.096), steel, parent=tool)
        add_box(f"{name}-shaft", (0, 0, -0.055), (0.064, 0.064, 0.11), color, parent=tool)
        add_box(f"{name}-gripper", (0, 0, -TOOL_OFFSET + 0.025),
                (0.18, 0.085, 0.055), steel, parent=tool)
        for x in (-0.082, 0.082):
            add_box(f"{name}-finger", (x, 0, -TOOL_OFFSET - 0.01),
                    (0.022, 0.042, 0.062), steel, parent=tool)
        if moving:
            payload = add_box(f"{name}-part", (0, 0, 0), (0.14, 0.11, PART_HEIGHT), color)
            rigs[name] = (elbow_node, links, tool, payload)
        viewer.add_world_text(name, (bx, by + facing * 0.19, 1.13), 0.104)

        for index, (x, y) in enumerate((pickup, dropoff)):
            add_box(f"{name}-station-{index}", (x, y, 0.851), (0.21, 0.18, 0.022), color)
            if index == 0 and not moving:
                add_box(f"{name}-part", (x, y, 0.898), (0.13, 0.11, 0.072), color)
            elif index == 1:
                viewer.add_world_text(f"{name} place", (x, y, 0.955), 0.055)

    def draw(arms, seconds, first_goal):
        from .profile_sensor import PROFILE

        trajectory = arms["A"][0]
        ticks = trajectory.nanoseconds
        now = seconds * 1e9
        index = max(0, min(len(ticks) - 2, bisect_right(ticks, now) - 1))
        start, end = ticks[index:index + 2]
        s = PROFILE.distance_at((now - start) / (end - start) * PROFILE.duration)
        local = (start + s * (end - start)) / 1e9
        for name, (elbow_node, links, tool, payload) in rigs.items():
            base, facing, _, dropoff = STATIONS[name]
            bx, by = base
            shoulder, elbow, wrist = (
                Point3(bx + facing * x, by + facing * (y - 0.40), z)
                for x, y, z in forward_kinematics(*arms[name][0].at(local))
            )
            elbow_node.setPos(elbow)
            for node, first, last in zip(links, (shoulder, elbow), (elbow, wrist)):
                node.setPos((first + last) * 0.5)
                node.lookAt(last)
            tool.setPos(wrist)
            release_tick = ticks[-1] if name == "D" else ticks[first_goal]
            if now >= release_tick - 0.001:
                payload.setPos(*dropoff, 0.898)
            else:
                payload.setPos(wrist.x, wrist.y, wrist.z - TOOL_OFFSET - PART_HEIGHT / 2)

    return draw


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--screenshot", type=Path)
    parser.add_argument("--top", action="store_true")
    args = parser.parse_args()
    show_layout(screenshot=args.screenshot, top_view=args.top)


def show_layout(*, screenshot=None, top_view=False, plan=None):
    from panda3d.core import ClockObject, Filename, PNMImage, loadPrcFileData

    loadPrcFileData("", "win-size 1200 780")
    if screenshot:
        loadPrcFileData("", "window-type offscreen\naudio-library-name null")
    viewer = Panda3DViewer(VisualStateBuffer(), title="SOCS | Facing four-arm cell")
    base = viewer._base
    base.setBackgroundColor(0.88, 0.91, 0.94, 1)

    def top():
        viewer.set_camera((0, -0.001, 5.35), (0, 0, 0.85), 52)

    def isometric():
        viewer.set_camera((2.9, -4.3, 4.1), (0, 0, 0.95), 48)

    try:
        draw = scene(viewer, moving=plan is not None)
        (top if top_view else isometric)()
        viewer.add_overlay_text("title", "Four-arm workcell", (-1.38, 0.88), 0.063)
        if plan is None:
            viewer.add_overlay_text("legend", "Raised blocks: pickup    Flat pads: place", (-1.38, 0.78), 0.040)
        else:
            arms, first_goal = plan
            trajectory = arms["A"][0]
            duration = trajectory.duration
            changeover = trajectory.nanoseconds[first_goal] / 1e9
            elapsed, playing = 0.0, True
            clock = ClockObject.getGlobalClock()
            viewer.add_overlay_text("legend", "", (-1.38, 0.78), 0.040)
            viewer.add_overlay_text("controls", "Space  Pause / play     R  Replay     T  Top     I  Isometric",
                                    (-1.38, -0.90), 0.041)

            def draw_plan():
                draw(arms, elapsed, first_goal)
                stage = "A/B/C transfer" if elapsed < changeover else "B retreats, D transfers"
                viewer.set_overlay_text("legend", f"{elapsed:.2f} s   {stage}")

            def animate(task):
                nonlocal elapsed, playing
                if playing:
                    elapsed = min(elapsed + clock.getDt(), duration)
                    draw_plan()
                    playing = elapsed < duration
                return task.cont

            def toggle():
                nonlocal playing
                playing = not playing

            def reset():
                nonlocal elapsed, playing
                elapsed, playing = 0.0, True
                draw_plan()

            draw_plan()
            viewer.bind_key("space", toggle)
            viewer.bind_key("r", reset)
            base.taskMgr.add(animate, "facing-layout-playback")
        viewer.bind_key("t", top)
        viewer.bind_key("i", isometric)
        if screenshot:
            base.graphicsEngine.renderFrame()
            base.graphicsEngine.renderFrame()
            image = PNMImage()
            if not (base.win.getScreenshot(image)
                    and image.write(Filename.fromOsSpecific(str(screenshot.resolve())))):
                raise RuntimeError(f"Could not save {screenshot}")
        else:
            viewer.run()
    finally:
        base.destroy()


if __name__ == "__main__":
    main()
