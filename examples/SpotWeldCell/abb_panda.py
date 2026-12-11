"""Show the ABB IRB 120 DEVS replay in Panda3D with RMFS-style controls."""

from argparse import ArgumentParser
from bisect import bisect_right
from functools import cache
from json import loads
from math import atan2, cos, degrees, hypot, isfinite, sin
from pathlib import Path
from struct import Struct, unpack_from

from examples.RMFS_Old.playback import bind_speed, playback_time, speed_label
from socs.visual3D.panda_viewer import Panda3DViewer
from socs.visualization.state import VisualStateBuffer

from .abb_irb120_demo import trace
from .abb_rollout import replay_attempts
from .abb_space_time import SPACING as ST_RRT_SPACING, plan_cell
from .abb_reference_rrt import plan_reference_cell
from .abb_pass_through import approve_a_junction
from . import abb_triangle
from .abb_inspection import PART_OFFSET, PART_SIZE, PICK_HEIGHT, tray_center
from .abb_stacking import STACK_TABLE_TOP, stack_height

ASSET = abb_triangle.ASSET
INK = (.12, .19, .24, 1)
ARM = (.96, .39, .08, 1)
TOOL = (.27, .41, .49, 1)
FLEET_COLORS = (ARM, (.10, .55, .76, 1), (.23, .59, .29, 1))


def triples(values):
    return list(zip(values[::3], values[1::3], values[2::3]))


@cache
def visual_mesh(index):
    """Read the original binary STL and smooth adjacent faces across shallow edges."""
    from panda3d.core import Vec3

    filename = "base_link.stl" if index == 0 else f"link_{index}.stl"
    blob = (ASSET.parent / "visual" / filename).read_bytes()
    record = Struct("<12fH")
    if len(blob) < 84 or len(blob) != 84 + unpack_from("<I", blob, 80)[0] * record.size:
        raise ValueError(f"Invalid binary STL asset: {filename}")
    vertices, faces, face_normals, neighbors = [], [], [], []
    index_by_position = {}
    for _, _, _, *record_values in record.iter_unpack(memoryview(blob)[84:]):
        corners = tuple(triples(record_values[:9]))
        a, b, c = map(lambda point: Vec3(*point), corners)
        normal = (b - a).cross(c - a)
        if not normal.normalize():
            continue
        face = []
        for corner in corners:
            if corner not in index_by_position:
                index_by_position[corner] = len(vertices)
                vertices.append(corner)
                neighbors.append([])
            vertex = index_by_position[corner]
            face.append(vertex)
            neighbors[vertex].append(normal)
        faces.append(tuple(face))
        face_normals.append(normal)

    def smooth_normal(vertex, normal):
        combined = Vec3(0)
        for neighbor in neighbors[vertex]:
            if neighbor.dot(normal) >= .766:  # Keep creases above about 40 degrees.
                combined += neighbor
        return combined.normalized()

    normals = tuple(tuple(smooth_normal(vertex, normal) for vertex in face)
                    for face, normal in zip(faces, face_normals, strict=True))
    return {"vertices": vertices, "triangles": faces, "corner_normals": normals}


def build_robot(viewer, *, geometry=None, color=ARM, name="IRB 120",
                tool=abb_triangle.GRIPPER, detailed=False):
    from panda3d.core import Vec3

    from examples.AGVSystem.run_panda import add_mesh

    if geometry is None:
        geometry = loads(ASSET.read_text(encoding="utf-8"))
    root = viewer._base.render.attachNewNode(name)
    flange = root
    joints = []
    for index, (vertices, faces) in enumerate(geometry["meshes"]):
        if index:
            offset, axis = geometry["joints"][index - 1]
            flange = flange.attachNewNode(f"J{index}")
            flange.setPos(*offset)
            joints.append((flange, Vec3(*(int(i == axis) for i in range(3)))))
        mesh = visual_mesh(index) if detailed else {
            "vertices": triples([value / 125 for value in vertices]),
            "triangles": triples(faces),
        }
        add_mesh(flange, {
            **mesh,
            "name": f"ABB link {index}",
            "color": INK if index in (0, 6) else color,
        })
    gripper = [
        viewer.add_box(name, center, size, TOOL, parent=flange)
        for name, center, size in tool
    ]
    return root, joints, gripper[2:]


def pose_robot(joints, angles):
    from panda3d.core import Quat

    for (joint, axis), angle in zip(joints, angles, strict=True):
        rotation = Quat()
        rotation.setFromAxisAngle(degrees(angle), axis)
        joint.setQuat(rotation)


class Playback:
    title = "ABB IRB 120 | Five-waypoint DEVSph replay"
    extra_keys = "G Gripper"
    brake_key = "B Brake run   "
    scene_scale = 1
    iso_azimuth = atan2(-1.9, 1.5)
    iso_elevation = atan2(1.25, hypot(1.5, 1.9))
    iso_distance = hypot(1.5, 1.9, 1.25)

    def __init__(self, viewer, stop_at, position):
        from panda3d.core import MouseButton, OrthographicLens

        self.viewer = viewer
        self.base = viewer._base
        self.accept = self.base.accept
        self.load_runs(stop_at)
        self.stop_mode = False
        self.playing = True
        self.speed = 1.0
        self.position = position
        self.wire = False
        self.build_scene()
        self.top_lens = OrthographicLens()
        self.iso_lens = self.base.camLens
        self.top_view = False
        self.zoom = 1.0
        self.pan = (0.0, 0.0)
        self.azimuth, self.elevation = self.iso_azimuth, self.iso_elevation
        self.drag_button = None
        self.drag_position = None
        self.base.disableMouse()
        self.base.setBackgroundColor(1, 1, 1, 1)
        for index in range(-5, 6):
            grid = (.79, .83, .86, 1)
            extent = .6 * self.scene_scale
            x = index * extent / 5
            viewer.add_polyline(((x, -extent, 0), (x, extent, 0)), grid, 1).setLightOff()
            viewer.add_polyline(((-extent, x, 0), (extent, x, 0)), grid, 1).setLightOff()
        self.info = [
            viewer.add_overlay_text("title", self.title,
                                    position=(-1.46, .87), scale=.055),
            viewer.add_overlay_text("phase", "", position=(-1.46, .73), scale=.041),
            viewer.add_overlay_text("axes", "", position=(-1.46, .65), scale=.036),
            viewer.add_overlay_text("keys", f"P Pause   U/D Speed   R Replay   {self.brake_key}{self.extra_keys}   "
                                    "T/I Top/Iso   +/- Zoom   Arrows Pan   H HUD   V Wire",
                                    position=(-1.46, -.91), scale=.037),
            viewer.add_overlay_text("mouse", "Left drag  Pan   Right drag  Orbit (Iso)   Wheel  Zoom",
                                    position=(-1.46, -.85), scale=.037),
        ]
        viewer.add_overlay_text("time", "", position=(-1.46, .80), scale=.043)
        viewer.bind_key("p", self.pause)
        viewer.bind_key("space", self.pause)
        viewer.bind_key("r", self.replay)
        if self.brake_key:
            viewer.bind_key("b", self.switch_run)
        viewer.bind_key("h", self.toggle_info)
        viewer.bind_key("v", self.toggle_wire)
        bind_speed(self, self.draw)
        self.base.accept("t", self.set_view, [True])
        self.base.accept("i", self.set_view, [False])
        for key, factor in (("=", 1.2), ("+", 1.2), ("-", 1 / 1.2),
                            ("wheel_up", 1.2), ("wheel_down", 1 / 1.2)):
            self.base.accept(key, self.zoom_view, [factor])
        for key, delta in (("left", (-.06, 0)), ("right", (.06, 0)),
                           ("up", (0, .06)), ("down", (0, -.06))):
            for suffix in ("", "-repeat"):
                self.base.accept(f"arrow_{key}{suffix}", self.pan_view, list(delta))
        self.mouse_bindings = {"pan": MouseButton.one(), "orbit": MouseButton.three()}
        for event, mode in (("mouse1", "pan"), ("mouse3", "orbit")):
            self.base.accept(event, self.begin_drag, [mode])
            self.base.accept(f"{event}-up", self.end_drag, [mode])
        if self.base.mouseWatcherNode is not None:
            self.base.taskMgr.add(self.poll_drag, "abb-camera-mouse")
        self.set_view(False)
        self.draw()

    def load_runs(self, stop_at):
        self.runs = {False: trace(), True: trace(stop_at)}
        self.times = {mode: [frame["time"] for frame in run] for mode, run in self.runs.items()}
        self.events = {
            mode: sorted({frame["time"] for frame in run if frame["event"]})
            for mode, run in self.runs.items()
        }

    def build_scene(self):
        self.robot, self.joints, self.fingers = build_robot(self.viewer)
        self.grip_open = True
        self.set_grip()
        self.viewer.bind_key("g", self.gripper)

    def set_view(self, top):
        self.top_view = top
        lens = self.top_lens if top else self.iso_lens
        self.base.cam.node().setLens(lens)
        camera = self.base.camera
        if top:
            aspect = self.base.getAspectRatio()
            height = 1.65 * self.scene_scale / self.zoom
            self.top_lens.setFilmSize(height * aspect, height)
            camera.setPos(.12, 0, 2.9)
            camera.setHpr(0, -90, 0)
        else:
            self.iso_lens.setFov(45)
            distance = self.iso_distance * self.scene_scale / self.zoom
            planar = distance * cos(self.elevation)
            camera.setPos(.12 + planar * cos(self.azimuth), planar * sin(self.azimuth),
                          .34 + distance * sin(self.elevation))
            camera.lookAt(.12, 0, .34)
        w, h = lens.getFilmSize()
        lens.setFilmOffset(self.pan[0] * w, self.pan[1] * h)

    def zoom_view(self, factor):
        self.zoom = min(4, max(.5, self.zoom * factor))
        self.set_view(self.top_view)

    def pan_view(self, dx, dy):
        self.pan = (self.pan[0] + dx, self.pan[1] + dy)
        self.set_view(self.top_view)

    def begin_drag(self, mode):
        mouse = self.base.mouseWatcherNode
        if mouse is not None and mouse.hasMouse() and (mode == "pan" or not self.top_view):
            self.drag_button = mode
            self.drag_position = (mouse.getMouseX(), mouse.getMouseY())

    def end_drag(self, mode):
        if self.drag_button == mode:
            self.drag_button = self.drag_position = None

    def poll_drag(self, task):
        mode = self.drag_button
        if mode is None:
            return task.cont
        mouse = self.base.mouseWatcherNode
        if not mouse.isButtonDown(self.mouse_bindings[mode]):
            self.end_drag(mode)
        elif mouse.hasMouse():
            position = (mouse.getMouseX(), mouse.getMouseY())
            if self.drag_position is not None:
                dx = position[0] - self.drag_position[0]
                dy = position[1] - self.drag_position[1]
                if dx or dy:
                    self.drag_view(mode, dx, dy)
            self.drag_position = position
        else:
            self.drag_position = None
        return task.cont

    def drag_view(self, mode, dx, dy):
        if mode == "pan":
            self.pan_view(-dx / 2, -dy / 2)
        elif not self.top_view:
            self.azimuth -= 2.8 * dx
            self.elevation = max(.30, min(1.40, self.elevation - 2.2 * dy))
            self.set_view(False)

    def toggle_info(self):
        for node in self.info:
            if node.isHidden():
                node.show()
            else:
                node.hide()

    def toggle_wire(self):
        self.wire = not self.wire
        if self.wire:
            self.robot.setRenderModeWireframe()
        else:
            self.robot.clearRenderMode()

    def set_grip(self):
        gap = .046 if self.grip_open else .008
        for sign, finger in zip((-1, 1), self.fingers):
            finger.setPos(.096, sign * (gap + .013) / 2, 0)

    def gripper(self):
        self.grip_open = not self.grip_open
        self.set_grip()

    def pause(self):
        self.playing = not self.playing

    def replay(self):
        self.position = 0
        self.playing = True
        self.draw()

    def switch_run(self):
        self.stop_mode = not self.stop_mode
        self.replay()

    def draw(self):
        times = self.times[self.stop_mode]
        run = self.runs[self.stop_mode]
        self.position = min(self.position, times[-1])
        index = bisect_right(times, self.position) - 1
        frame = run[index]
        angles = frame["angles"]
        if index + 1 < len(run):
            fraction = (self.position - times[index]) / (times[index + 1] - times[index])
            angles = [a + (b - a) * fraction for a, b in zip(angles, run[index + 1]["angles"])]
        pose_robot(self.joints, angles)
        self.draw_clock()
        mode = "Brake run" if self.stop_mode else "Normal run"
        self.viewer.set_overlay_text("phase", f"{mode} | {frame['phase']} {frame['event']}")
        self.viewer.set_overlay_text("axes", "   ".join(
            f"J{i} {phase}" for i, phase in enumerate(frame["axes"], 1)
        ))

    def draw_clock(self):
        self.viewer.set_overlay_text("time",
                                     f"Simulation time: {self.position:.3f} s | {speed_label(self.speed)}")

    def advance(self, seconds):
        if self.playing:
            end = self.times[self.stop_mode][-1]
            self.position = playback_time(self.position, seconds, self.speed, end,
                                          self.events[self.stop_mode])
            self.draw()
            if self.position >= end:
                self.playing = False


class TrianglePlayback(Playback):
    title = "ABB IRB 120 | Three-arm DEVS cell"
    extra_keys = "O Boxes"
    starts_loaded = False

    def __init__(self, viewer, stop_at, position, spacing, *,
                 reserved=False, inspection=False, stacking=False, title=None):
        self.spacing = spacing
        self.reserved = reserved
        self.inspection = inspection
        self.stacking = stacking
        self.handling = inspection or stacking
        if title is not None:
            self.title = title
        elif stacking:
            self.title = "ABB IRB 120 | Build and dismantle the cube stack"
        elif inspection:
            self.title = "ABB IRB 120 | Shared inspection station"
        elif reserved:
            self.title = "ABB IRB 120 | Three-arm DEVS cell with sweep reservations"
        self.scene_scale = max(1.4, 1 + .65 * spacing)
        super().__init__(viewer, stop_at, position)

    def load_runs(self, stop_at):
        self.runs, self.times, self.events = {}, {}, {}
        self.operations = {}
        for mode, stop in ((False, None), (True, stop_at)):
            frames, outputs, events = abb_triangle.replay(
                self.spacing, stop, sample_rate=25 if self.stacking else 50,
                reserved=self.reserved, inspection=self.inspection, stacking=self.stacking,
            )
            self.runs[mode] = frames
            self.times[mode] = [frame[0] for frame in frames]
            self.events[mode] = events
            self.operations[mode] = outputs

    def build_scene(self):
        geometry = loads(ASSET.read_text(encoding="utf-8"))
        local_boxes = abb_triangle.local_link_boxes(geometry)
        self.arms, self.boxes = [], []
        self.workpieces = []
        self.show_boxes = False
        for name, (origin, heading), color in zip("ABC", abb_triangle.bases(self.spacing), FLEET_COLORS):
            root, joints, fingers = build_robot(self.viewer, geometry=geometry, color=color, name=f"ABB {name}")
            root.setPos(*origin)
            root.setH(degrees(heading))
            self.viewer.add_world_text(f"ABB {name}", (*origin[:2], .16),
                                       scale=.09, color=INK)
            parents = [root, *(node for node, _ in joints)]
            tool_specs = list(abb_triangle.tool_boxes(self.handling))
            if self.handling:
                x, y = tray_center((origin, heading))
                render = self.base.render
                position = (x, y, PICK_HEIGHT - (PART_OFFSET - .120))
                self.viewer.add_box(f"tray {name}", (x, y, .16), (.14, .14, .03), TOOL)
                part = self.viewer.add_box(f"part {name}", position, (PART_SIZE,) * 3, color)
                self.viewer.add_world_text(f"Tray {name}", (x, y, .12), scale=.06, color=INK)
                self.workpieces.append((part, render, joints[-1][0], position, fingers))
            specs = local_boxes + tool_specs
            parents.extend([parents[-1]] * len(tool_specs))
            for parent, (label, center, size) in zip(parents, specs, strict=True):
                wire = self.viewer.add_box(label, center, size, (1, 1, 1, 1), parent=parent)
                wire.setLightOff()
                wire.setRenderModeWireframe()
                wire.setDepthWrite(False)
                wire.setDepthTest(False)
                wire.hide()
                self.boxes.append((len(self.arms), label, wire))
            self.arms.append((root, joints))
        if self.stacking:
            self.viewer.add_box("stack table", (0, 0, STACK_TABLE_TOP / 2),
                                (.20, .20, STACK_TABLE_TOP), TOOL)
            self.viewer.add_world_text("STACK", (0, 0, .12), scale=.07, color=INK)
        elif self.inspection:
            self.viewer.add_box("inspection pedestal", (0, 0, .10), (.19, .19, .20), TOOL)
            self.viewer.add_box("inspection surface", (0, 0, .203), (.20, .20, .015), (.34, .60, .65, 1))
            self.viewer.add_world_text("INSPECTION", (0, 0, .12), scale=.07, color=INK)
        self.viewer.bind_key("o", self.toggle_boxes)

    def toggle_boxes(self):
        self.show_boxes = not self.show_boxes
        self.draw()

    def toggle_wire(self):
        self.wire = not self.wire
        for root, _ in self.arms:
            if self.wire:
                root.setRenderModeWireframe()
            else:
                root.clearRenderMode()

    def draw(self):
        times = self.times[self.stop_mode]
        self.position = min(self.position, times[-1])
        _, poses, phases, contacts = self.runs[self.stop_mode][bisect_right(times, self.position) - 1]
        self.draw_scene(poses, phases, contacts)

    def draw_scene(self, poses, phases, contacts):
        for (_, joints), angles in zip(self.arms, poses, strict=True):
            pose_robot(joints, angles)
        hit_boxes = {item for a, left, b, right in contacts for item in ((a, left), (b, right))}
        for index, label, node in self.boxes:
            hit = (index, label) in hit_boxes
            if hit or self.show_boxes:
                node.setColor(*((1, .08, .08, 1) if hit else (.16, .37, .58, 1)))
                node.show()
            else:
                node.hide()
        self.draw_clock()
        self.viewer.set_overlay_text("phase", "   ".join(f"{name} {phase}" for name, phase in zip("ABC", phases)))
        if contacts:
            a, left, b, right = contacts[0]
            status = f"OBB overlap ({len(contacts)}): {'ABC'[a]} {left} / {'ABC'[b]} {right}"
        else:
            status = "OBB: clear at current sample"
            if ((self.reserved or self.handling) and "Waiting" in phases
                    and self.position == self.times[self.stop_mode][-1]):
                status += " | Pending commands blocked"
        if self.stacking:
            status += " | " + self.draw_stack()
        elif self.inspection:
            status += " | " + self.draw_workpieces()
        self.viewer.set_overlay_text("axes", status)

    def draw_workpieces(self):
        stages = dict.fromkeys("ABC", "At tray")
        for time, port in self.operations[self.stop_mode]:
            if time > self.position:
                break
            name, event = port[1:].split("_", 1)
            stage = {"pick": "Carrying", "inspected": "Inspected", "place": "Returned"}.get(event)
            if stage is not None:
                stages[name] = stage
        for (part, render, flange, position, fingers), stage in zip(self.workpieces, stages.values()):
            loaded = stage in ("Carrying", "Inspected")
            part.reparentTo(flange if loaded else render)
            part.setPos(*((PART_OFFSET, 0, 0) if loaded else position))
            gap = PART_SIZE if loaded else .046
            for sign, finger in zip((-1, 1), fingers):
                finger.setPos(.096, sign * (gap + .013) / 2, 0)
        return " / ".join(f"{name} {stage}" for name, stage in stages.items())

    def draw_stack(self):
        location = {name: ("gripper" if self.starts_loaded else "tray", name) for name in "ABC"}
        for time, port in self.operations[self.stop_mode]:
            if time > self.position:
                break
            name, event = port[1:].split("_", 1)
            taken = "CBA"["ABC".index(name)]
            if event == "pick":
                location[name] = ("gripper", name)
            elif event == "stacked":
                location[name] = ("stack", name)
            elif event == "retrieved":
                location[taken] = ("gripper", name)
            elif event == "place":
                location[taken] = ("tray", name)

        loaded = {arm for place, arm in location.values() if place == "gripper"}
        for cube, (place, arm) in location.items():
            part = self.workpieces["ABC".index(cube)][0]
            _, render, flange, tray, _ = self.workpieces["ABC".index(arm)]
            if place == "gripper":
                part.reparentTo(flange)
                part.setPos(PART_OFFSET, 0, 0)
            else:
                part.reparentTo(render)
                part.setPos(*((0, 0, stack_height("ABC".index(cube))) if place == "stack" else tray))
        for name, (_, _, _, _, fingers) in zip("ABC", self.workpieces):
            gap = PART_SIZE if name in loaded else .046
            for sign, finger in zip((-1, 1), fingers):
                finger.setPos(.096, sign * (gap + .013) / 2, 0)
        return " / ".join(f"{cube}: {place} {arm}" if place != "stack" else f"{cube}: stack"
                          for cube, (place, arm) in location.items())


class SpaceTimePlayback(TrianglePlayback):
    title = "ABB IRB 120 | DEVS-backed space-time RRT"
    brake_key = ""
    extra_keys = "L Tool paths   O Boxes"
    starts_loaded = True

    def __init__(self, viewer, position, spacing, *, reference_guided=False, pass_through=False):
        self.reference_guided = reference_guided
        self.pass_through = pass_through
        self.junction = None
        title = "ABB IRB 120 | Reference-guided RRT with clearance waits" if reference_guided else self.title
        super().__init__(viewer, None, position, spacing, stacking=True, title=title)

    def load_runs(self, stop_at):
        if self.reference_guided:
            plan = plan_reference_cell(self.spacing)
            if self.pass_through:
                plan, self.junction = approve_a_junction(plan, self.spacing)
            frames, placements, schedule, (waits, _) = plan
            frames = [
                (t, poses, tuple(
                    "Waiting" if any(arm == name and start <= t < end for arm, start, end in waits) else phase
                    for name, phase in zip("ABC", phases, strict=True)
                ), contacts)
                for t, poses, phases, contacts in frames
            ]
        else:
            frames, placements, schedule, _ = plan_cell(self.spacing, trays=True)
        self.runs = {False: frames}
        self.times = {False: [frame[0] for frame in frames]}
        self.operations = {False: placements}
        self.events = {False: sorted({
            *(motion.time for motion in schedule), *(time for time, _ in placements),
            self.times[False][-1],
        })}

    def build_scene(self):
        super().build_scene()
        geometry = loads(ASSET.read_text(encoding="utf-8"))
        local_boxes = abb_triangle.local_link_boxes(geometry)
        self.routes = self.base.render.attachNewNode("ST-RRT tool paths")
        frames = self.runs[False]
        for index, (name, placement, color) in enumerate(zip("ABC", abb_triangle.bases(self.spacing), FLEET_COLORS)):
            points = [
                abb_triangle.robot_boxes(placement, poses[index], geometry["joints"],
                                         local_boxes, payload=True)[-1][1].center
                for _, poses, _, _ in frames
            ]
            route = self.viewer.add_polyline(points, color, 2.5)
            route.setName(f"{name} tool path")
            route.setLightOff()
            route.reparentTo(self.routes)
        self.viewer.bind_key("l", self.toggle_routes)

    def toggle_routes(self):
        if self.routes.isHidden():
            self.routes.show()

    def draw_scene(self, poses, phases, contacts):
        super().draw_scene(poses, phases, contacts)
        if self.junction is not None and self.position <= self.junction.time + .45:
            decision = self.junction
            self.viewer.set_overlay_text(
                "phase", "   ".join(f"{name} {phase}" for name, phase in zip("ABC", phases))
                + f" | A junction {decision.time:.3f}s: {decision.kind}",
            )
        else:
            self.routes.hide()


class RolloutPlayback(TrianglePlayback):
    title = "ABB IRB 120 | DEVS collision rollback"
    brake_key = ""

    def load_runs(self, stop_at):
        attempts, result = replay_attempts(self.spacing)
        self.attempts = attempts
        self.result = result
        self.retry_at = attempts[0][-1][0] + .85
        self.attempt_times = [[frame[0] for frame in frames] for frames in attempts]
        collision_or_end = self.attempt_times[0][-1]
        if len(attempts) > 1:
            end = self.retry_at + self.attempt_times[1][-1]
            events = (collision_or_end, self.retry_at, end)
        else:
            end = collision_or_end
            events = (end,)
        self.times = {False: (0, end)}
        self.events = {False: events}

    def draw(self):
        end = self.times[False][-1]
        self.position = min(self.position, end)
        retry = len(self.attempts) > 1 and self.position >= self.retry_at
        frames = self.attempts[int(retry)]
        elapsed = self.position - self.retry_at if retry else self.position
        index = bisect_right(self.attempt_times[int(retry)], elapsed + 1e-10) - 1
        time, poses, phases, contacts = frames[index]
        self.draw_scene(poses, phases, contacts)
        if self.position >= end:
            label = "Accepted last clear node" if self.result and self.result.truncated else (
                "Accepted full rollout" if self.result else "Candidate discarded"
            )
        elif retry:
            label = "Replay from parent snapshot"
        elif contacts:
            label = "Collision detected | restoring parent snapshot"
        else:
            label = "First attempt"
        self.viewer.set_overlay_text("time", f"Simulation time: {time:.3f} s | {speed_label(self.speed)}")
        self.viewer.set_overlay_text("phase", label)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--stop-at", type=float, help="Brake-run command time in seconds.")
    parser.add_argument("--brake", action="store_true", help="Start in the brake-run scenario.")
    parser.add_argument("--at", type=float, default=0, help="Initial pose time.")
    parser.add_argument("--screenshot", type=Path, help="Render one PNG and exit.")
    parser.add_argument("--triangle", action="store_true", help="Show the three-arm coupled cell.")
    parser.add_argument("--reserve", action="store_true", help="Use the three-arm sweep reservation controller.")
    task = parser.add_mutually_exclusive_group()
    task.add_argument("--inspect", action="store_true", help="Run the shared part inspection job.")
    task.add_argument("--stack", action="store_true", help="Build and dismantle a shared cube stack.")
    task.add_argument("--rollout", action="store_true", help="Replay a collision and its clear DEVS prefix.")
    task.add_argument("--st-rrt", action="store_true", help="Find and replay space-time paths for three placements.")
    task.add_argument("--sp-rrt", action="store_true", help="Follow static paths and wait for clearance.")
    parser.add_argument("--pass-through", action="store_true", help="Approve a non-stop A junction in SP-RRT.")
    parser.add_argument("--spacing", type=float, help="Triangle side length in metres.")
    args = parser.parse_args()
    if args.pass_through and not args.sp_rrt:
        parser.error("--pass-through requires --sp-rrt.")
    triangle = args.triangle or args.reserve or args.inspect or args.stack
    default_spacing = ST_RRT_SPACING if args.st_rrt or args.sp_rrt else (
        .70 if args.rollout else (.78 if args.inspect or args.stack else (1.30 if args.reserve else 1.10))
    )
    spacing = args.spacing if args.spacing is not None else default_spacing
    default_stop = 38 if args.stack else (6.4 if args.inspect else (3.5 if args.reserve else 2.5))
    stop_at = args.stop_at if args.stop_at is not None else default_stop
    single_end = trace()[-1]["time"]
    end = 75 if args.stack else (
        3 * 11.10 if args.inspect else (3 * single_end if args.reserve else single_end + (.70 if triangle else 0))
    )
    if not 0 <= stop_at <= end or not isfinite(args.at) or args.at < 0:
        parser.error("Use a stop time within the demo time range and a finite nonnegative pose time.")
    if not isfinite(spacing) or spacing <= 0:
        parser.error("--spacing must be positive and finite.")
    if (args.rollout or args.st_rrt or args.sp_rrt) and (args.brake or args.stop_at is not None):
        parser.error("The planning demos supply their own motion endpoints.")

    from panda3d.core import ClockObject, Filename, PNMImage, loadPrcFileData

    loadPrcFileData("", "win-size 1440 900\naudio-library-name null")
    if args.screenshot:
        loadPrcFileData("", "window-type offscreen")
    viewer = Panda3DViewer(VisualStateBuffer(), title="SOCS | ABB IRB 120")
    base = viewer._base
    try:
        if args.st_rrt or args.sp_rrt:
            playback = SpaceTimePlayback(viewer, args.at, spacing, reference_guided=args.sp_rrt,
                                         pass_through=args.pass_through)
        elif args.rollout:
            playback = RolloutPlayback(viewer, stop_at, args.at, spacing)
        elif triangle:
            playback = TrianglePlayback(viewer, stop_at, args.at, spacing, reserved=args.reserve,
                                        inspection=args.inspect, stacking=args.stack)
        else:
            playback = Playback(viewer, stop_at, args.at)
        if args.brake:
            playback.stop_mode = True
            playback.position = args.at
            playback.draw()
        if args.screenshot:
            for _ in range(2):
                base.graphicsEngine.renderFrame()
            image = PNMImage()
            if not base.win.getScreenshot(image) or not image.write(
                Filename.fromOsSpecific(str(args.screenshot.resolve()))
            ):
                raise RuntimeError(f"Could not write {args.screenshot}")
            return
        clock = ClockObject.getGlobalClock()

        def update(task):
            playback.advance(clock.getDt())
            return task.cont

        base.taskMgr.add(update, "abb-playback")
        viewer.run()
    finally:
        base.destroy()


if __name__ == "__main__":
    main()
