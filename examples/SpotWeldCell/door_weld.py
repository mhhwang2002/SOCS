"""Measure unscheduled inter-robot OBB overlaps on four door edges."""

from argparse import ArgumentParser
from dataclasses import dataclass
from itertools import combinations
from math import acos, atan2, cos, degrees, dist, hypot, isfinite, pi, remainder, sin, tau
from pathlib import Path

from socs.spatial import OBB
from socs.visual3D.panda_viewer import Panda3DViewer
from socs.visualization.state import VisualStateBuffer

from .abb_panda import FLEET_COLORS, build_robot, pose_robot, triples
from .abb_triangle import local_link_boxes, robot_boxes, transform
from .spot_weld_cell import (ASSET, AXES, BODY, ELECTRODE_TIPS,
                             STEEL, TCP, TRANSFER_TIME, electrode_travel, gun_parts, loads,
                             smooth, within_limits)

OUTWARD = {"top": (0, 1), "left": (-1, 0), "right": (1, 0), "bottom": (0, -1)}
CYCLE = 2.
TCP_RETRACT = .012
SHEET = (
    ("sheet top", OBB((0, 0, 1.335), AXES, (.66, .001, .075))),
    ("sheet bottom", OBB((0, 0, .56), AXES, (.66, .001, .08))),
    ("sheet left", OBB((-.59, 0, .95), AXES, (.07, .001, .31))),
    ("sheet right", OBB((.59, 0, .95), AXES, (.07, .001, .31))),
)
DOOR_STANDS = tuple(OBB((x, .07, .24), AXES, (.03, .04, .24)) for x in (-.59, .59))


@dataclass(frozen=True)
class Edge:
    name: str
    side: str
    base: tuple[float, float, float]
    scale: float
    first: tuple[float, float]
    last: tuple[float, float]
    start_home: tuple[float, float, float]
    end_home: tuple[float, float, float]
    jaw_axis: tuple[float, float, float] = (0., 1., 0.)
    gun_scale: float = 1.
    ceiling: bool = False
    edge_fan: float = 0.

    @property
    def welds(self):
        return tuple(tuple(a + (b - a) * i / 7 for a, b in zip(self.first, self.last))
                     for i in range(8))

    @property
    def tool_axes(self):
        return self.tool_axes_at(0.)

    def tool_axes_at(self, point_x, twist=0.):
        """World-frame tool X (entry) and Z (electrode stroke)."""
        magnitude = hypot(*self.jaw_axis)
        if not isfinite(magnitude) or magnitude == 0:
            raise ValueError("The electrode stroke axis must be finite and nonzero.")
        normal = scaled(self.jaw_axis, 1 / magnitude)
        x, z = OUTWARD[self.side]
        if self.edge_fan:
            # Fan the entry toward the corners while keeping the electrode axis fixed.
            angle = self.edge_fan * point_x / .43
            x, z = z * sin(angle), z * cos(angle)
        entry = (x, 0., z)
        projected = tuple(a - dot(entry, normal) * b for a, b in zip(entry, normal))
        length = hypot(*projected)
        if length < 1e-9:
            raise ValueError("The electrode stroke axis is parallel to the edge entry direction.")
        entry = scaled(projected, 1 / length)
        tangent = cross(normal, entry)
        return tuple(cos(twist) * a + sin(twist) * b for a, b in zip(entry, tangent)), normal

    def angle_solutions(self, point, twist=0.):
        entry, normal = self.tool_axes_at(point[0], twist)
        entry, normal = self.mount_vector(entry), self.mount_vector(normal)
        length = TCP * self.gun_scale + .072
        relative = self.mount_vector(tuple(target - base for target, base in zip(point, self.base)))
        wx, wy, wz = (value / self.scale - length * direction
                      for value, direction in zip(relative, entry))
        wz -= .29
        radial = hypot(wx, wy)
        azimuth = atan2(wy, wx)
        yaw = azimuth - pi / 2
        upper, fore = .270, hypot(.302, .070)
        bend_cos = (radial**2 + wz**2 - upper**2 - fore**2) / (2 * upper * fore)
        if -1 <= bend_cos <= 1:
            for bend in (acos(bend_cos), -acos(bend_cos)):
                shoulder = atan2(radial, wz) - atan2(fore * sin(bend), upper + fore * cos(bend))
                elbow = bend - atan2(.302, .070)
                pitch = shoulder + elbow
                ca, sa, cp, sp = cos(azimuth), sin(azimuth), cos(pitch), sin(pitch)
                # Decompose the wrist rotation in its X-Y-X joint order.
                frame_x = (ca * cp, sa * cp, -sp)
                frame_y = (-sa, ca, 0.)
                frame_z = (ca * sp, sa * sp, cp)
                tool_y = cross(normal, entry)
                r00, r10, r20 = (dot(axis, entry) for axis in (frame_x, frame_y, frame_z))
                r01, r02 = dot(frame_x, tool_y), dot(frame_x, normal)
                wrist_y = atan2(hypot(r10, r20), r00)
                wrist_x = atan2(r10, -r20)
                tip_x = atan2(r01, r02)
                for j4, j5, j6 in ((wrist_x, wrist_y, tip_x),
                                   (wrist_x + pi, -wrist_y, tip_x + pi)):
                    angles = yaw, shoulder, elbow, remainder(j4, tau), j5, remainder(j6, tau)
                    if within_limits(angles):
                        yield angles

    def angles(self, point):
        angles = next(self.angle_solutions(point), None)
        if angles is not None:
            return angles
        raise ValueError(f"{self.name} cannot reach {point} within its joint limits.")

    def mount_vector(self, vector):
        x, y, z = vector
        return (-x, y, -z) if self.ceiling else (x, y, z)

    def world_point(self, point):
        return tuple(a + b for a, b in zip(self.base, self.mount_vector(point)))


EDGES = (
    Edge("A", "top", (0., -.45, 1.60), 1., (-.43, 1.27), (.43, 1.27),
         (-.48, -.28, 1.02), (-.48, -.28, 1.02), gun_scale=.80, ceiling=True, edge_fan=40*pi/180),
    Edge("B", "left", (-.68, -.34, .78), 1., (-.53, 1.17), (-.53, .73),
         (-.43, -.12, .98), (-.43, -.12, .98), gun_scale=.25),
    Edge("C", "right", (.68, -.34, .78), 1., (.53, .73), (.53, 1.17),
         (.43, -.12, .98), (.43, -.12, .98), gun_scale=.25),
    Edge("D", "bottom", (0, -.45, .26), 1., (.43, .63), (-.43, .63),
         (.32, -.17, .68), (.32, -.17, .68), gun_scale=.80, edge_fan=-50*pi/180),
)
DURATION = 8 * CYCLE + TRANSFER_TIME


def interpolate(start, end, fraction):
    alpha = smooth(fraction)
    return tuple(a + (b - a) * alpha for a, b in zip(start, end))


def dot(a, b):
    return sum(u * v for u, v in zip(a, b))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y * w - z * v, z * u - x * w, x * v - y * u


def tcp_pose(edge, point, closure=0.):
    """Translate the fixed tip along the tool's world-frame electrode axis."""
    x, z = point
    _, axis = edge.tool_axes
    return tuple(value - TCP_RETRACT * edge.scale * edge.gun_scale * (1 - closure) * direction
                 for value, direction in zip((x, 0., z), axis))


def door_gun(closure):
    """Keep the TCP-side tip fixed to the flange and move the opposite jaw."""
    for name, (x, y, z), (sx, sy, sz), color in gun_parts(1):
        if name in ELECTRODE_TIPS:
            # Extend the contact face inwards by 1 mm in the simplified gun.
            z -= .0005 if z > 0 else -.0005
            sz += .001
        if name in ("moving electrode", "moving tip"):
            z += electrode_travel(closure)
        yield name, (x, y, z), (sx, sy, sz), color


def sample(edge, time):
    if time <= 0:
        return edge.start_home, 0., "Home"
    if time >= DURATION:
        return edge.end_home, 0., "Home"
    if time >= 8 * CYCLE:
        return interpolate(tcp_pose(edge, edge.last), edge.end_home,
                           (time - 8 * CYCLE) / TRANSFER_TIME), 0., "Return home"
    index, phase = divmod(time, CYCLE)
    points = edge.welds
    target = points[int(index)]
    if phase < 1.2:
        start = tcp_pose(edge, points[int(index) - 1]) if index else edge.start_home
        return interpolate(start, tcp_pose(edge, target), phase / 1.2), 0., "Transfer" if index else "Approach"
    if phase < 1.45:
        closure = smooth((phase - 1.2) / .25)
        return tcp_pose(edge, target, closure), closure, "Close"
    if phase < 1.75:
        return tcp_pose(edge, target, 1.), 1., "Weld"
    closure = 1 - smooth((phase - 1.75) / .25)
    return tcp_pose(edge, target, closure), closure, "Open"


def scaled(values, factor):
    return tuple(value * factor for value in values)


def moving_boxes(edge, time, joints, links):
    point, closure, phase = sample(edge, time)
    return phase, pose_boxes(edge, edge.angles(point), closure, joints, links)


def pose_boxes(edge, angles, closure, joints, links):
    local_boxes = robot_boxes(((0, 0, 0), pi / 2), angles, joints, links)[:7]
    boxes = [(name, OBB(edge.world_point(bounds.center),
                        tuple(edge.mount_vector(axis) for axis in bounds.axes), bounds.half_sizes))
             for name, bounds in local_boxes]
    wrist = boxes[-1][1]
    origin = transform(wrist.center, wrist.axes, scaled(links[-1][1], -1))
    gun_scale = edge.scale * edge.gun_scale
    boxes.extend((name, OBB(transform(origin, wrist.axes, scaled(center, gun_scale)),
                            wrist.axes, scaled(size, gun_scale / 2)))
                 for name, center, size, _ in door_gun(closure))
    return boxes


def collision_models(geometry):
    link_specs = local_link_boxes(geometry)
    return {
        edge.name: (
            [(scaled(offset, edge.scale), axis) for offset, axis in geometry["joints"]],
            [(name, scaled(center, edge.scale), scaled(size, edge.scale))
             for name, center, size in link_specs],
        ) for edge in EDGES
    }


def triangle_hits_box(vertices, obstacle):
    """Clip a mesh triangle to the interior of an axis-aligned obstacle."""
    polygon = list(vertices)
    for axis, (center, half) in enumerate(zip(obstacle.center, obstacle.half_sizes)):
        for sign in (-1, 1):
            plane = half - 1e-7
            clipped = []
            for a, b in zip(polygon, polygon[1:] + polygon[:1]):
                da = plane - sign * (a[axis] - center)
                db = plane - sign * (b[axis] - center)
                if da >= 0:
                    clipped.append(a)
                if (da >= 0) != (db >= 0):
                    fraction = da / (da - db)
                    clipped.append(tuple(u + (v - u) * fraction for u, v in zip(a, b)))
            if not clipped:
                return False
            polygon = clipped
    return True


def pedestal_parts(edge):
    x, y, height = edge.base
    if edge.ceiling:
        return (("A overhead beam", OBB((0., y, height + .045), AXES, (.80, .095, .045))),)
    return ((f"{edge.name} pedestal", OBB((x, y, height / 2), AXES, (.095, .095, height / 2))),)


def fixture_obstacles():
    return (*SHEET, ("left stand", DOOR_STANDS[0]), ("right stand", DOOR_STANDS[1]),
            *(part for edge in EDGES if edge.base[2] for part in pedestal_parts(edge)))


def fixture_hits(edge, phase, boxes, links, meshes, obstacles):
    for index, (part, bounds) in enumerate(boxes):
        candidates = [(name, obstacle) for name, obstacle in obstacles
                      if not name.startswith(f"{edge.name} ") and bounds.intersects(obstacle)]
        if not candidates:
            continue
        if index >= len(links):
            for name, obstacle in candidates:
                if name.startswith("sheet ") and part in ELECTRODE_TIPS:
                    if name == f"sheet {edge.side}" and phase in ("Close", "Weld", "Open"):
                        continue
                    inner_tip = OBB(bounds.center, bounds.axes, scaled(bounds.half_sizes, 1 - 1e-6))
                    if not inner_tip.intersects(obstacle):
                        continue
                yield name, part
            continue
        origin = transform(bounds.center, bounds.axes, scaled(links[index][1], -1))
        vertices, triangles = meshes[index]
        world = [transform(origin, bounds.axes, scaled(point, edge.scale)) for point in vertices]
        for name, obstacle in candidates:
            if any(triangle_hits_box((world[a], world[b], world[c]), obstacle)
                   for a, b, c in triangles):
                yield name, part


def link_meshes(geometry):
    return [(triples([value / 125 for value in vertices]), triples(faces))
            for vertices, faces in geometry["meshes"]]


def overlaps(fleet):
    for a, b in combinations(fleet, 2):
        phase_a, left = fleet[a]
        phase_b, right = fleet[b]
        hit = next(((name_a, name_b) for name_a, box_a in left for name_b, box_b in right
                    if box_a.intersects(box_b)), None)
        if hit:
            yield (a, b), (phase_a, phase_b), hit


def baseline(interval=.02, *, edges=EDGES):
    """Return consecutive sampled overlap runs for each robot pair."""
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    models = collision_models(geometry)
    meshes = link_meshes(geometry)
    obstacles = fixture_obstacles()
    events = {pair: [] for pair in combinations((e.name for e in edges), 2)}
    workpiece = {}
    for step in range(round(DURATION / interval) + 1):
        time = step * interval
        fleet = {edge.name: moving_boxes(edge, time, *models[edge.name]) for edge in edges}
        for edge in edges:
            phase, boxes = fleet[edge.name]
            hits = {}
            for name, part in fixture_hits(edge, phase, boxes, models[edge.name][1],
                                           meshes, obstacles):
                hits.setdefault(name, set()).add(part)
            for name, parts in hits.items():
                count, seen = workpiece.get((edge.name, name), (0, set()))
                workpiece[edge.name, name] = count + 1, seen | parts
        for pair, phases, hit in overlaps(fleet):
            runs = events[pair]
            if runs and runs[-1]["end"] == step - 1:
                runs[-1]["end"] = step
                runs[-1]["phases"].add(phases)
            else:
                runs.append(dict(start=step, end=step, hit=hit, phases={phases}))
    return events, workpiece


class DoorCamera:
    def __init__(self, base, floor=None):
        from panda3d.core import MouseButton

        self.base = base
        self.floor = floor
        self.buttons = {"pan": MouseButton.one(), "orbit": MouseButton.three()}
        self.drag = None
        self.pointer = None
        base.disableMouse()
        for event, mode in (("mouse1", "pan"), ("mouse3", "orbit")):
            base.accept(event, self.begin_drag, [mode])
            base.accept(event + "-up", self.end_drag, [mode])
        base.accept("wheel_up", self.zoom, [1 / 1.12])
        base.accept("wheel_down", self.zoom, [1.12])
        if base.mouseWatcherNode is not None:
            base.taskMgr.add(self.poll_drag, "door-camera-drag")
        self.reset()

    def reset(self, top=False):
        self.target = (0, -.15, .86)
        offset = (1.75, -3.65, 1.50)
        self.radius = dist((0, 0, 0), offset)
        self.azimuth = atan2(offset[1], offset[0])
        self.elevation = pi / 2 if top else atan2(offset[2], hypot(*offset[:2]))
        self.pan = (0., 0.)
        self.apply()

    def apply(self):
        camera = self.base.camera
        x, y, z = self.target
        planar = self.radius * cos(self.elevation)
        camera.setPos(x + planar * cos(self.azimuth), y + planar * sin(self.azimuth),
                      z + self.radius * sin(self.elevation))
        if self.elevation == pi / 2:
            camera.setHpr(0, -90, 0)
        else:
            camera.lookAt(*self.target)
        if self.floor is not None:
            if self.elevation < 0:
                self.floor.hide()
            else:
                self.floor.show()
        lens = self.base.camLens
        lens.setFov(43)
        width, height = lens.getFilmSize()
        lens.setFilmOffset(self.pan[0] * width, self.pan[1] * height)

    def zoom(self, factor):
        self.radius = min(8., max(1.25, self.radius * factor))
        self.apply()

    def begin_drag(self, mode):
        mouse = self.base.mouseWatcherNode
        if mouse is not None and mouse.hasMouse():
            self.drag = mode
            self.pointer = (mouse.getMouseX(), mouse.getMouseY())

    def end_drag(self, mode):
        if self.drag == mode:
            self.drag = self.pointer = None

    def move_drag(self, mode, dx, dy):
        if mode == "pan":
            # A full window drag moves the framing by only 24% of the view.
            self.pan = tuple(min(.24, max(-.24, position - delta * .12))
                             for position, delta in zip(self.pan, (dx, dy)))
        else:
            self.azimuth -= 2.3 * dx
            self.elevation = min(1.55, max(-1.55, self.elevation - 1.6 * dy))
        self.apply()

    def poll_drag(self, task):
        mode = self.drag
        if mode is not None:
            mouse = self.base.mouseWatcherNode
            if not mouse.isButtonDown(self.buttons[mode]):
                self.end_drag(mode)
            elif mouse.hasMouse():
                position = (mouse.getMouseX(), mouse.getMouseY())
                if self.pointer is not None and position != self.pointer:
                    dx, dy = (current - prior for current, prior in zip(position, self.pointer))
                    self.move_drag(mode, dx, dy)
                self.pointer = position
            else:
                self.pointer = None
        return task.cont


def animate(start, screenshot=None, *, top=False, planned=None, edges=EDGES):
    from panda3d.core import Filename, PNMImage, loadPrcFileData

    loadPrcFileData("", "win-size 1440 900\naudio-library-name null")
    if screenshot:
        loadPrcFileData("", "window-type offscreen")
    viewer = Panda3DViewer(VisualStateBuffer(), title="SOCS | Opening edge welding")
    base = viewer._base
    try:
        geometry = loads(ASSET.read_text(encoding="utf-8"))
        if planned is None:
            models = collision_models(geometry)
            meshes = link_meshes(geometry)
            duration = DURATION
        else:
            selected, order, cost, frame_interval, frames = planned
            duration = (len(frames) - 1) * frame_interval
        obstacles = fixture_obstacles()
        floor = viewer.add_box("floor", (0, -.18, -.023), (1.85, 1.32, .04), STEEL)
        for name, obstacle in obstacles:
            viewer.add_box(name, obstacle.center, scaled(obstacle.half_sizes, 2),
                           BODY if name.startswith("sheet ") else STEEL)
        robots = {}
        markers = []
        colors = (*FLEET_COLORS, (.69, .42, .77, 1))
        for edge, color in zip(EDGES, colors, strict=True):
            if edge not in edges or (planned is not None and edge != selected):
                continue
            x, y, height = edge.base
            root, joints, _ = build_robot(viewer, geometry=geometry, color=color,
                                          name=f"Robot {edge.name}", tool=(), detailed=True)
            root.setPos(*edge.base)
            root.setHpr(90, 180 if edge.ceiling else 0, 0)
            root.setScale(edge.scale)
            gun = tuple(viewer.add_box(name, scaled(center, edge.gun_scale),
                                       scaled(size, edge.gun_scale), paint, parent=joints[-1][0])
                        for name, center, size, paint in door_gun(1))
            robots[edge.name] = root, joints, gun
            for px, pz in edge.welds:
                markers.append(viewer.add_box("weld point", (px, -.001, pz), (.012, .004, .012), color))
            label_z = height + .045 if edge.ceiling else height * .65
            label_x = x - .18 if edge.ceiling else x
            viewer.add_world_text(edge.name, (label_x, y - .145, label_z), scale=.056)

        camera = DoorCamera(base, floor)
        viewer.bind_key("i", camera.reset)
        viewer.bind_key("t", lambda: camera.reset(top=True))
        if top:
            camera.reset(top=True)
        title = ("SHEET OPENING | Inside-edge spot welding" if planned is None else
                 f"ROBOT {selected.name} | Selected A* weld plan")
        viewer.add_overlay_text("title", title,
                                position=(-1.43, .88), scale=.052)
        viewer.add_overlay_text("state", "", position=(-1.43, .79), scale=.044)
        viewer.add_overlay_text("overlap", "", position=(-1.43, .70),
                                scale=.047, color=(1, .55, .42, 1))
        viewer.add_overlay_text("keys", "Wheel  Zoom     Left drag  Pan     Right drag  Orbit"
                                "     R  Replay     U / D  Speed     T / I  Views",
                                position=(-1.43, -.91), scale=.040)
        if planned is not None:
            route = " > ".join(str(point + 1) for point in order)
            viewer.add_overlay_text("route", f"Home > {route} > Home   |   Joint travel {cost:.2f} rad",
                                    position=(-1.43, .62), scale=.037)

        def update(time):
            if planned is not None:
                index = min(round(time / frame_interval), len(frames) - 1)
                angles, closure, phase, active = frames[index]
                _, joints, gun = robots[selected.name]
                pose_robot(joints, angles)
                for node, (_, center, _, _) in zip(gun, door_gun(closure), strict=True):
                    node.setPos(*scaled(center, selected.gun_scale))
                for number, marker in enumerate(markers):
                    marker.setColorScale(*(2, 2, 1, 1) if number == active else (1, 1, 1, 1))
                point = f"   Point {active + 1}" if active is not None else ""
                viewer.set_overlay_text("state", f"{time:05.2f} s   {phase}{point}")
                viewer.set_overlay_text("overlap", "   ".join(f"J{i} {degrees(q):+.1f}°"
                                        for i, q in enumerate(angles, 1)))
                return
            fleet = {edge.name: moving_boxes(edge, time, *models[edge.name]) for edge in edges}
            pairs = [pair for pair, _, _ in overlaps(fleet)]
            highlighted = {name for pair in pairs for name in pair}
            workpiece = []
            warnings_by_robot = {}
            for edge in edges:
                point, closure, _ = sample(edge, time)
                phase, boxes = fleet[edge.name]
                contacts = {name for name, _ in fixture_hits(edge, phase, boxes,
                            models[edge.name][1], meshes, obstacles)}
                if contacts:
                    workpiece.append(edge.name)
                    warnings_by_robot[edge.name] = ", ".join(sorted(contacts))
                root, joints, gun = robots[edge.name]
                pose_robot(joints, edge.angles(point))
                for node, (_, center, _, _) in zip(gun, door_gun(closure), strict=True):
                    node.setPos(*scaled(center, edge.gun_scale))
                if edge.name in highlighted or edge.name in workpiece:
                    root.setColorScale(2, .24, .24, 1)
                else:
                    root.clearColorScale()
            phases = "   ".join(f"{name} {phase}" for name, (phase, _) in fleet.items())
            viewer.set_overlay_text("state", f"{time:05.2f} s   {phases}")
            warnings = []
            if pairs:
                warnings.append("Robot OBB: " + ", ".join("-".join(p) for p in pairs))
            if workpiece:
                warnings.extend(f"{name}: {warnings_by_robot[name]}" for name in workpiece)
            viewer.set_overlay_text("overlap", "   |   ".join(warnings))

        update(min(start, duration))
        if screenshot:
            for _ in range(2):
                base.graphicsEngine.renderFrame()
            image = PNMImage()
            path = Filename.fromOsSpecific(str(screenshot.resolve()))
            if not base.win.getScreenshot(image) or not image.write(path):
                raise RuntimeError(f"Could not save {screenshot}")
            return

        time = min(start, duration)
        speed = 1.
        previous = 0.
        viewer.add_overlay_text("speed", "Speed 1x", position=(-1.43, -.83), scale=.037)

        def play(task):
            nonlocal time, previous
            time = min(time + (task.time - previous) * speed, duration)
            previous = task.time
            update(time)
            return task.done if time >= duration else task.cont

        def replay():
            nonlocal time, previous
            time, previous = min(start, duration), 0.
            update(time)
            base.taskMgr.remove("door-weld-play")
            base.taskMgr.add(play, "door-weld-play")

        def change_speed(factor):
            nonlocal speed
            speed = min(4., max(.25, speed * factor))
            viewer.set_overlay_text("speed", f"Speed {speed:g}x")

        viewer.bind_key("r", replay)
        viewer.bind_key("u", lambda: change_speed(2.))
        viewer.bind_key("d", lambda: change_speed(.5))
        replay()
        viewer.run()
    finally:
        base.destroy()


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--robots", choices=("AD", "ABCD"), default="ABCD",
                        help="Select nominal arms without changing the fixture or optimizing poses.")
    parser.add_argument("--animate", action="store_true", help="Play the Panda3D animation.")
    parser.add_argument("--time", type=float, default=0., help="Animation start or screenshot time.")
    parser.add_argument("--screenshot", type=Path, help="Render an animation frame to PNG.")
    parser.add_argument("--top", action="store_true", help="Start in the top view.")
    args = parser.parse_args()
    if not isfinite(args.time) or not 0 <= args.time <= DURATION:
        parser.error(f"--time must be between 0 and {DURATION:.2f} seconds")
    edges = tuple(e for e in EDGES if e.name in args.robots)
    if args.animate or args.screenshot:
        animate(args.time, args.screenshot, top=args.top, edges=edges)
        return
    interval = .02
    events, workpiece = baseline(interval, edges=edges)
    print(f"Nominal makespan: {DURATION:.2f} s, OBB sample interval: {interval:.3f} s")
    for (a, b), runs in events.items():
        print(f"{a}-{b}: {len(runs)} episodes, "
              f"{sum(run['end'] - run['start'] + 1 for run in runs)} samples")
        for run in runs:
            first, last = (run[key] * interval for key in ("start", "end"))
            phases = ", ".join("/".join(pair) for pair in sorted(run["phases"]))
            print(f"  {first:.2f}-{last:.2f} s  {phases}  first hit: {' / '.join(run['hit'])}")
    for (robot, fixture), (count, parts) in sorted(workpiece.items()):
        print(f"{robot}-{fixture}: {count} samples  {', '.join(sorted(parts))}")
    if not workpiece:
        print("No sheet, stand or neighboring pedestal contacts.")


if __name__ == "__main__":
    main()
