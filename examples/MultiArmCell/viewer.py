"""Panda3D replay driven by the MultiArmCell DEVS event trace."""

from bisect import bisect_right

from socs.visual3D.panda_viewer import Panda3DViewer
from socs.visualization.state import VisualStateBuffer


COLORS = {
    "A": (0.94, 0.49, 0.14, 1), "B": (0.14, 0.58, 0.88, 1),
    "C": (0.20, 0.68, 0.36, 1), "D": (0.63, 0.39, 0.82, 1),
}


def arm_pose(route, events, seconds):
    """Interpolate within the DEVS segment active at the replay time."""
    if seconds < events[0][0]:
        return route[0], "waiting"
    for index, (start, end) in enumerate(zip(events, events[1:])):
        if seconds < end[0]:
            fraction = (seconds - start[0]) / (end[0] - start[0])
            position = tuple(a + fraction * (b - a) for a, b in zip(route[index], route[index + 1]))
            return position, "moving"
    return route[-1], "finished"


def create_scene(viewer, routes, trace, release):
    box = viewer.add_box
    box("surface", (0, 0, 0.84), (4.7, 3.65, 0.08), (0.68, 0.75, 0.80, 1))
    box("shared crossing", (0, 0, 0.885), (0.43, 0.43, 0.012), (0.87, 0.77, 0.39, 1))
    nodes = {}
    events = {}
    for name, route in routes.items():
        color = COLORS[name]
        viewer.add_polyline(((x, y, 0.90) for x, y, _z in route), color, 4)
        for index, (x, y, _z) in enumerate(route):
            box(f"{name}-{index}", (x, y, 0.904), (0.10, 0.10, 0.015), color)
        viewer.add_world_text(name, (route[0][0], route[0][1], 1.22), 0.12)
        nodes[name] = box(name, route[0], (0.2, 0.2, 0.2), color)
        events[name] = tuple(event for event in trace if event[2] == name)

    viewer.set_camera((3.25, -4.7, 4.5), (0, 0, 0.9), 46)
    policy = "Waypoint release" if release else "Whole-route reservation"
    viewer.add_overlay_text("policy", policy, (-1.36, 0.87), 0.065)
    viewer.add_overlay_text("state", "", (-1.36, 0.76), 0.048)
    viewer.add_overlay_text("controls", "Space  Pause / play     R  Replay", (-1.36, -0.90), 0.042)

    def draw(seconds):
        states = {}
        for name, route in routes.items():
            position, status = arm_pose(route, events[name], seconds)
            nodes[name].setPos(*position)
            states[name] = status
        viewer.set_overlay_text(
            "state", f"{seconds:4.1f} s    " + "    ".join(f"{name}: {status}" for name, status in states.items())
        )

    return draw


def create_articulated_scene(viewer, trace, release, profile_reports=False, trajectories=None,
                             *, coupled_plan=False):
    from panda3d.core import Point3

    from examples.SingleArmCell.motion import LINK_LENGTH, PART_HEIGHT, TOOL_OFFSET, forward_kinematics
    from examples.SingleArmCell.cell_geometry import DUAL_OBSTACLES
    from examples.SingleArmCell.sweep_view import sweep_wireframe

    from .articulated import arm_reservations, arm_subsweeps, arm_trajectories
    from .profile_sensor import PROFILE

    box = viewer.add_box
    steel = (0.24, 0.30, 0.35, 1)
    obstacles = DUAL_OBSTACLES
    if coupled_plan:
        from .coupled_rrt import workcell_obstacles

        obstacles = workcell_obstacles({name: offset for name, (_, offset) in trajectories.items()})
    for name, center, size in obstacles:
        if name == "worktable":
            box(name, center, size, (0.64, 0.72, 0.78, 1))
        elif trajectories is not None:
            box(name, center, size, (0.78, 0.27, 0.22, 1))
    if coupled_plan:
        groups = dict.fromkeys(trajectories, ())
    elif not profile_reports:
        sweeps, _ = arm_reservations(trajectories)
        groups = {name: tuple((sweep,) for sweep in route) for name, route in sweeps.items()}
    else:
        groups = arm_subsweeps(trajectories)
    arms = {}
    for name, (trajectory, offset) in (trajectories if trajectories is not None else arm_trajectories()).items():
        color = COLORS[name]
        box("base", (offset, 0.40, 0.90), (0.30, 0.29, 0.12), steel)
        box("pedestal", (offset, 0.40, 1.06), (0.18, 0.18, 0.24), color)
        box("shoulder", (offset, 0.40, 1.17), (0.15, 0.15, 0.15), steel)
        viewer.add_world_text(name, (offset, 0.58, 1.03), 0.10)
        elbow = box("elbow", (0, 0, 0), (0.14, 0.14, 0.14), steel)
        links = tuple(box("link", (0, 0, 0), (width, LINK_LENGTH, width), color)
                      for width in (0.11, 0.085))
        tool = elbow.getParent().attachNewNode("tool")
        box("wrist", (0, 0, TOOL_OFFSET), (0.096, 0.096, 0.096), steel, parent=tool)
        box("shaft", (0, 0, 0.091), (0.064, 0.064, 0.10), color, parent=tool)
        box("gripper", (0, 0, 0.042), (0.18, 0.085, 0.036), steel, parent=tool)
        for x in (-0.082, 0.082):
            box("finger", (x, 0, 0.005), (0.022, 0.042, 0.064), steel, parent=tool)
        box("payload", (0, 0, -PART_HEIGHT / 2), (0.14, 0.11, PART_HEIGHT), color, parent=tool)
        reservations = tuple(
            tuple(sweep_wireframe(elbow.getParent(), sweep, color[:3]) for sweep in pieces)
            for pieces in groups[name]
        )
        for pieces in reservations:
            for node in pieces:
                node.setAlphaScale(0.16 if profile_reports else 0.26)
                node.hide()
        events = tuple(event for event in trace if event[2] == name and event[1] in ("start", "passed"))
        reports = tuple(event for event in trace if event[2] == name and event[1] in ("phase", "clearance"))
        ticks = tuple((tick,) for tick in trajectory.nanoseconds)
        times = tuple(event[0] for event in events)
        arms[name] = (trajectory, offset, elbow, links, tool, reservations, events, ticks, times, reports)

    if len(arms) == 4:
        viewer.set_camera((-0.45, -7.10, 3.50), (-1.95, 0.0, 1.1), 49)
    else:
        viewer.set_camera((1.0, -4.5, 2.75), (-0.65, 0.0, 1.1), 46)
    policy = "Waypoint release" if release else "Whole-route reservation"
    if coupled_plan:
        policy = "Coupled RRT-Connect"
    elif profile_reports:
        policy = "PSensor profile release"
    viewer.add_overlay_text("policy", policy, (-1.36, 0.87), 0.065)
    viewer.add_overlay_text("state", "", (-1.36, 0.76), 0.048)
    legend = "Both arms share the same segment progress" if coupled_plan else "Wireframes: approved swept volumes"
    viewer.add_overlay_text("legend", legend, (-1.36, 0.67), 0.040)
    if not coupled_plan:
        viewer.add_overlay_text("reserved", "", (-1.36, 0.59), 0.040)
    if profile_reports and not coupled_plan:
        viewer.add_overlay_text("report", "", (-1.36, 0.51), 0.040)
    viewer.add_overlay_text("controls", "Space  Pause / play     R  Replay", (-1.36, -0.90), 0.042)

    def draw(seconds):
        states = {}
        reserved = []
        for name, (trajectory, offset, elbow, links, tool, reservations, events, ticks, times, reports) in arms.items():
            (position,), status = arm_pose(ticks, events, seconds)
            progress = bisect_right(times, seconds) - 1
            piece = 0
            if profile_reports and status == "moving":
                start, end = times[progress:progress + 2]
                fraction = PROFILE.distance_at((seconds - start) * PROFILE.duration / (end - start))
                first, last = trajectory.nanoseconds[progress:progress + 2]
                position = first + fraction * (last - first)
                if not coupled_plan:
                    confirmed = next((reported for time, _, _, reported in reversed(reports)
                                      if start <= time <= seconds), 0.0)
                    count = len(reservations[progress])
                    piece = bisect_right(range(count), confirmed, key=lambda step: step / count) - 1
            local_seconds = position / 1_000_000_000
            joints = forward_kinematics(*trajectory.at(local_seconds))
            shoulder, elbow_position, wrist = (Point3(x + offset, y, z) for x, y, z in joints)
            elbow.setPos(elbow_position)
            for node, start, end in zip(links, (shoulder, elbow_position), (elbow_position, wrist)):
                node.setPos((start + end) * 0.5)
                node.lookAt(end)
            tool.setPos(wrist.x, wrist.y, wrist.z - TOOL_OFFSET)
            indices = range(progress if release else 0, len(reservations)) if status == "moving" else ()
            for index, pieces in enumerate(reservations):
                if index in indices:
                    removed = piece if index == progress else 0
                    label = f"{name} {index}–{index + 1}"
                    if profile_reports:
                        label += f" ({len(pieces) - removed}/{len(pieces)})"
                    reserved.append(label)
                for subindex, node in enumerate(pieces):
                    if index in indices and (index != progress or subindex >= piece):
                        node.show()
                    else:
                        node.hide()
            states[name] = status
        viewer.set_overlay_text(
            "state", f"{seconds:4.1f} s    " + "    ".join(f"{name}: {status}" for name, status in states.items())
        )
        if not coupled_plan:
            viewer.set_overlay_text("reserved", "Reserved: " + (", ".join(reserved) or "none"))
        if profile_reports and not coupled_plan:
            last_report = next((event for event in reversed(trace)
                                if event[0] <= seconds and event[1] in ("phase", "clearance", "passed")), None)
            if last_report:
                time, kind, name, _ = last_report
                viewer.set_overlay_text("report", f"Last report: {name} {kind} at {time:.2f} s")
            else:
                viewer.set_overlay_text("report", "Last report: none")

    return draw


def play(routes, trace, release, *, articulated=False, profile_reports=False, arms=None,
         coupled_plan=False):
    from panda3d.core import ClockObject, loadPrcFileData

    loadPrcFileData("", "win-size 1180 760")
    viewer = Panda3DViewer(VisualStateBuffer(), title="SOCS | Multi-arm cell")
    base = viewer._base
    base.setBackgroundColor(0.90, 0.93, 0.95, 1)
    try:
        draw = (create_articulated_scene(viewer, trace, release, profile_reports, arms,
                                         coupled_plan=coupled_plan) if articulated
                else create_scene(viewer, routes, trace, release))
        duration = trace[-1][0]
        clock = ClockObject.getGlobalClock()
        seconds = 0.0
        playing = True
        draw(seconds)

        def toggle():
            nonlocal playing
            playing = not playing

        def reset():
            nonlocal seconds, playing
            seconds = 0.0
            playing = True
            draw(seconds)

        def tick(task):
            nonlocal seconds, playing
            if playing:
                seconds = min(seconds + clock.getDt(), duration)
                draw(seconds)
                playing = seconds < duration
            return task.cont

        viewer.bind_key("space", toggle)
        viewer.bind_key("r", reset)
        base.taskMgr.add(tick, "multi-arm-replay")
        viewer.run()
    finally:
        base.destroy()
