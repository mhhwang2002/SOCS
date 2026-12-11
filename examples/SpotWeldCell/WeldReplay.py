"""Interactive Panda3D playback of individually selected A/D planners."""

from json import loads

from socs.spatial import Sweep
from socs.visual3D.panda_sweep import draw_sweep
from socs.visual3D.panda_viewer import Panda3DViewer
from socs.visualization.state import VisualStateBuffer

from .MultiRobotPathPlanner import occupancy
from .WeldPointPlanner import FRAME_INTERVAL
from .abb_panda import build_robot, pose_robot
from .door_weld import ASSET, BODY, STEEL, DoorCamera, door_gun, scaled


def animate_traffic(arms, tracks, traffic, method, *, highlights=(), show_sweeps=False):
    from panda3d.core import loadPrcFileData

    loadPrcFileData("", "win-size 1200 800\naudio-library-name null")
    title = {"sweeping": "CoupledSweepingRRT", "timed": "CoupledTimedRRT",
             "before": "Before | No traffic control", "fifo": "FIFO traffic control"}[method]
    viewer = Panda3DViewer(VisualStateBuffer(), title=f"SpotWeldCell | {title}")
    base = viewer._base
    try:
        geometry = loads(ASSET.read_text(encoding="utf-8"))
        floor = viewer.add_box("floor", (0, -.18, -.023), (1.85, 1.32, .04), STEEL)
        for name, box in arms[0].obstacles:
            viewer.add_box(name, box.center, scaled(box.half_sizes, 2),
                           BODY if name.startswith("sheet ") else STEEL)
        rigs = {}
        colors = ((.12, .57, .84, 1), (.88, .52, .10, 1))
        if len(arms) == 4:
            colors = (colors[0], (.39, .73, .26, 1), (.73, .37, .77, 1), colors[1])
        for arm, color in zip(arms, colors, strict=True):
            edge = arm.edge
            root, joints, _ = build_robot(viewer, geometry=geometry, color=color,
                                          name=f"Robot {edge.name}", tool=(), detailed=True)
            root.setPos(*edge.base)
            root.setHpr(90, 180 if edge.ceiling else 0, 0)
            root.setScale(edge.scale)
            gun = tuple(viewer.add_box(name, scaled(center, edge.gun_scale), scaled(size, edge.gun_scale),
                                       paint, parent=joints[-1][0])
                        for name, center, size, paint in door_gun(0.))
            rigs[edge.name] = edge, root, joints, gun
            for index, (x, z) in enumerate(edge.welds, 1):
                viewer.add_box("weld point", (x, -.002, z), (.009, .004, .009), color)
                viewer.add_world_text(str(index), (x, -.015, z + .035), scale=.027)

        camera = DoorCamera(base, floor)
        viewer.bind_key("i", camera.reset)
        viewer.bind_key("t", lambda: camera.reset(top=True))
        viewer.add_overlay_text("title", title, position=(-1.41, .91), scale=.055)
        viewer.add_overlay_text("status", "", position=(-1.41, .82), scale=.042)
        if show_sweeps:
            viewer.add_overlay_text("sweep legend", "Thick: approved stage   |   Thin: stationary",
                                    position=(-1.41, .75), scale=.035)
        viewer.add_overlay_text("controls", "Right drag  Orbit     P  Pause     R  Replay     U / D  Speed     T / I  View",
                                position=(-1.41, -.91), scale=.037)
        active_commands = {name: tuple(item for item in traffic.executed if item.command.robot == name)
                           for name in tracks}
        last = max(map(len, tracks.values())) - 1
        arms_by_name = {arm.edge.name: arm for arm in arms}
        sweep_root = base.render.attachNewNode("command occupancy")
        sweep_key = None
        clock = 0.
        speed = 1.
        paused = False
        previous = 0.

        def update_sweeps(tick, active_by_name):
            nonlocal sweep_key
            if not show_sweeps or tick == sweep_key:
                return
            sweep_key = tick
            for child in sweep_root.getChildren():
                child.removeNode()
            for index, (name, track) in enumerate(tracks.items()):
                active = active_by_name[name]
                if active is None:
                    frames = (occupancy(arms_by_name[name], *track[min(tick, len(track) - 1)]),)
                    moving = False
                else:
                    frames, moving = active.remaining_stage(tick)
                regions = tuple(dict.fromkeys(box for frame in frames for box in frame.regions))
                draw_sweep(sweep_root, Sweep(3, regions), colors[index],
                           thickness=2. if moving else 1.)

        def update():
            tick = min(round(clock / FRAME_INTERVAL), last)
            active_by_name = {
                name: next((item for item in commands
                            if item.start <= tick < item.start + item.command.duration), None)
                for name, commands in active_commands.items()
            }
            update_sweeps(tick, active_by_name)
            overlapping = tick in highlights
            states = []
            for name, (edge, root, joints, gun) in rigs.items():
                if overlapping:
                    root.setColor(1., .14, .10, 1., 1)
                else:
                    root.clearColor()
                angles, closure = tracks[name][min(tick, len(tracks[name]) - 1)]
                pose_robot(joints, angles)
                for node, (_, center, _, _) in zip(gun, door_gun(closure), strict=True):
                    node.setPos(*scaled(center, edge.gun_scale))
                active = active_by_name[name]
                state = "Home" if tick >= traffic.completed.get(name, float("inf")) else "Waiting"
                if active is not None:
                    state = active.command.label
                states.append(f"{name}  {state}")
            alert = "Inter-robot overlap   |   " if overlapping else ""
            viewer.set_overlay_text("status", f"{tick * FRAME_INTERVAL:05.2f} s   |   {speed:g}x   |   "
                                    + alert + "   |   ".join(states))

        def play(task):
            nonlocal clock, previous
            if not paused:
                clock = min(clock + (task.time - previous) * speed, last * FRAME_INTERVAL)
                update()
            previous = task.time
            return task.cont

        def pause():
            nonlocal paused
            paused = not paused

        def replay():
            nonlocal clock, paused
            clock, paused = 0., False
            update()

        def change_speed(factor):
            nonlocal speed
            speed = min(4., max(.25, speed * factor))
            update()

        viewer.bind_key("p", pause)
        viewer.bind_key("r", replay)
        viewer.bind_key("u", lambda: change_speed(2.))
        viewer.bind_key("d", lambda: change_speed(.5))
        update()
        base.taskMgr.add(play, "weld-traffic-replay")
        viewer.run()
    finally:
        base.destroy()
