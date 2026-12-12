"""Three ABB arms in a coupled DEVS cell with sampled inter-arm OBB checks."""

from itertools import combinations
from json import loads
from math import atan2, cos, hypot, inf, isfinite, radians, sin, sqrt
from pathlib import Path

from socs.devs import CoupledDEVS, DEVSph
from socs.devs.TESBase import PortValue
from socs.spatial import AABB, CollisionDetector, OBB, Sweep, SweepReservationManager
from socs.robots.serial_arm import JointRobot
from socs.robots.serial_arm.abb_irb120 import (
    SIM_ACCELERATION_LIMITS as SIM_ACCELERATION_LIMITS,
    SPEED_LIMITS as SPEED_LIMITS,
    SPEED_LIMITS_DEG_S as SPEED_LIMITS_DEG_S,
)
from socs.robots.serial_arm.joint_profile import plan_profiles

from .abb_inspection import PAYLOAD, PICK, PLACE, SCANNED, inspection_path
from .abb_stacking import STAGES, stack_jobs
from .six_axis_demo import WAYPOINTS_DEG

ASSET = Path(__file__).with_name("assets") / "abb_irb120" / "geometry.json"
GRIPPER = (
    ("flange adapter", (.009, 0, 0), (.018, .064, .064)),
    ("gripper body", (.0415, 0, 0), (.047, .094, .048)),
    ("finger L", (.096, -.0295, 0), (.062, .013, .028)),
    ("finger R", (.096, .0295, 0), (.062, .013, .028)),
)


def tool_boxes(payload=False):
    if not payload:
        return GRIPPER
    # Enclose each finger from the displayed open pose to the grip pose.
    fingers = tuple((name, (x, y * (.027 / .0295), z), (sx, sy + .005, sz))
                    for name, (x, y, z), (sx, sy, sz) in GRIPPER[2:])
    return (*GRIPPER[:2], *fingers, PAYLOAD)


def bases(spacing):
    """Return world translations and inward headings for an equilateral triangle."""
    height = sqrt(3) * spacing / 2
    points = ((-spacing / 2, -height / 3, 0), (spacing / 2, -height / 3, 0),
              (0, 2 * height / 3, 0))
    return tuple((point, atan2(-point[1], -point[0])) for point in points)


def local_link_boxes(geometry):
    boxes = []
    for index, (vertices, _) in enumerate(geometry["meshes"]):
        lower = [min(vertices[axis::3]) / 125 for axis in range(3)]
        upper = [max(vertices[axis::3]) / 125 for axis in range(3)]
        boxes.append((
            f"link {index}", tuple((a + b) / 2 for a, b in zip(lower, upper)),
            tuple(b - a for a, b in zip(lower, upper)),
        ))
    return boxes


def transform(origin, basis, local):
    return tuple(value + sum(step * axis[i] for step, axis in zip(local, basis))
                 for i, value in enumerate(origin))


def robot_boxes(base, angles, joints, local_boxes, *, payload=False):
    origin, heading = base
    c, s = cos(heading), sin(heading)
    basis = [(c, s, 0), (-s, c, 0), (0, 0, 1)]
    boxes = []

    def append(spec):
        name, center, size = spec
        boxes.append((name, OBB(transform(origin, basis, center), tuple(basis),
                                tuple(side / 2 for side in size))))

    append(local_boxes[0])
    for (offset, axis), angle, spec in zip(joints, angles, local_boxes[1:], strict=True):
        origin = transform(origin, basis, offset)
        a, b = (axis + 1) % 3, (axis + 2) % 3
        c, s = cos(angle), sin(angle)
        u, v = basis[a], basis[b]
        basis[a] = tuple(c*x + s*y for x, y in zip(u, v))
        basis[b] = tuple(-s*x + c*y for x, y in zip(u, v))
        append(spec)
    for spec in tool_boxes(payload):
        append(spec)
    return boxes


def arm_path(index):
    yaw_offset = (-12, 0, 12)[index]
    return tuple((t, tuple(map(radians, (q[0] + yaw_offset, *q[1:]))))
                 for t, q in WAYPOINTS_DEG)


def motion_sweeps(base, points, joints, local_boxes, *, payload=False, oriented=False):
    """Conservative world-space envelopes for each segment and its braking poses."""
    _, profiles = plan_profiles(points, SPEED_LIMITS, SIM_ACCELERATION_LIMITS)
    lengths = [hypot(*offset) for offset, _ in joints]
    radii = []
    specs = (*local_boxes, *tool_boxes(payload))
    for part, (_, center, size) in enumerate(specs):
        depth = min(part, len(joints))
        reach = hypot(*(abs(c) + side / 2 for c, side in zip(center, size)))
        radii.append(tuple(sum(lengths[axis + 1:depth]) + reach for axis in range(depth)))

    for segment in profiles:
        lows = [[inf] * 3 for _ in radii]
        highs = [[-inf] * 3 for _ in radii]
        regions = []
        duration = segment[0].duration
        brake = [axis.cruise_speed ** 2 / (2 * limit)
                 for axis, limit in zip(segment, SIM_ACCELERATION_LIMITS)]
        for step in range(8):
            a, b = duration * step / 8, duration * (step + 1) / 8
            mid = (a + b) / 2
            angles = tuple(axis.at(mid)[0] for axis in segment)
            # Every axis is monotonic within the segment. Bound its deviation
            # from the midpoint and then add its greatest braking rotation.
            deviations = [max(abs(q - axis.at(a)[0]), abs(q - axis.at(b)[0])) + braking
                          for q, axis, braking in zip(angles, segment, brake)]
            boxes = robot_boxes(base, angles, joints, local_boxes, payload=payload)
            for index, ((_, box), reach) in enumerate(zip(boxes, radii, strict=True)):
                margin = sum(radius * angle for radius, angle in zip(reach, deviations)) + 1e-9
                if oriented:
                    regions.append(OBB(box.center, box.axes, tuple(size + margin for size in box.half_sizes)))
                    continue
                for coord in range(3):
                    extent = margin + sum(abs(axis[coord]) * size for axis, size in
                                          zip(box.axes, box.half_sizes))
                    lows[index][coord] = min(lows[index][coord], box.center[coord] - extent)
                    highs[index][coord] = max(highs[index][coord], box.center[coord] + extent)
        if not oriented:
            regions.extend(AABB(tuple(lo), tuple(hi)) for lo, hi in zip(lows, highs))
        yield Sweep(3, tuple(regions))


class ReservationController(DEVSph):
    """Issue approved paths and release reservations on actual robot reports."""

    def __init__(self, placements, joints, local_boxes, *, inspection=False, paths=None):
        super().__init__("Reservation controller")
        self.placements = dict(zip("ABC", placements, strict=True))
        self.joints = joints
        self.local_boxes = local_boxes
        self.inspection = inspection
        self.paths = paths if paths is not None else {
            name: inspection_path(self.placements[name]) if inspection else arm_path(index)
            for index, name in enumerate("ABC")
        }
        self.sweeps = {name: tuple(motion_sweeps(base, self.paths[name], joints, local_boxes,
                                                payload=inspection))
                       for name, base in self.placements.items()}
        self.add_input_ports("?stop")
        for name in self.paths:
            self.add_input_ports(*(f"?{name}_{event}" for event in ("waypoint", "done", "stopped")))
            self.add_output_ports(f"!{name}_path")

    def _occupancy(self, name, angles):
        boxes = robot_boxes(self.placements[name], angles, self.joints, self.local_boxes,
                            payload=self.inspection)
        return Sweep(3, tuple(box for _, box in boxes))

    def milestone(self, command, waypoint):
        return {PICK: "pick", SCANNED: "inspected", PLACE: "place"}.get(waypoint)

    def set_initial_state(self):
        manager = SweepReservationManager({
            name: self._occupancy(name, path[0][1]) for name, path in self.paths.items()
        })
        self.set_state(("Dispatch", {"manager": manager, "pending": list(self.paths), "halted": False}))

    @property
    def waiting(self):
        return tuple(self._variable.pending)

    def tau(self):
        return 0 if self.phase == "Dispatch" else inf

    def delta_y(self):
        state = self._variable
        commands = []
        while state.pending:
            name = state.pending[0]
            if state.manager.request(name, name, self.sweeps[name]):
                break
            state.pending.pop(0)
            commands.append(PortValue(f"!{name}_path", (name, self.paths[name])))
        self.phase = "Waiting"
        return commands

    def delta_x(self, event):
        if event is None:
            return False
        state = self._variable
        if event.port == "?stop":
            state.halted = True
            state.pending.clear()
            self.phase = "Halted"
            return True
        name, kind = event.port[1:].split("_")
        command = event.value[0]
        if command is None:
            return False  # Idle arm acknowledged the cell stop.
        occupancy = self._occupancy(name, event.value[-1])
        if kind == "stopped":
            state.manager.report_stopped(name, command, occupancy)
        else:
            released = event.value[1] if kind == "waypoint" else len(self.sweeps[name])
            state.manager.report_progress(name, command, released, occupancy)
        if state.pending and not state.halted:
            self.phase = "Dispatch"
            return True
        return False


class StackController(ReservationController):
    """Schedule local handling independently and order transfers at the shared stack."""

    def __init__(self, placements, joints, local_boxes):
        self.jobs = {(name, stage): job for level, (name, base) in enumerate(zip("ABC", placements))
                     for stage, job in stack_jobs(base, level).items()}
        super().__init__(placements, joints, local_boxes, inspection=True, paths={
            name: self.jobs[name, "prepare"].path for name in "ABC"
        })
        prepared = self.sweeps
        self.sweeps = {
            (name, stage): prepared[name] if stage == "prepare" else
            tuple(motion_sweeps(self.placements[name], job.path, joints, local_boxes, payload=True, oriented=True))
            for (name, stage), job in self.jobs.items()
        }

    def set_initial_state(self):
        super().set_initial_state()
        self._variable.completed = set()

    def milestone(self, command, waypoint):
        index, label = self.jobs[command].marker
        return label if waypoint == index else None

    @staticmethod
    def _eligible(name, stage, completed):
        level = "ABC".index(name)
        if stage == "stack":
            return level == 0 or ("ABC"[level - 1], "stack") in completed
        if stage == "retrieve":
            preceding = ("C", "stack") if level == 0 else ("ABC"[level - 1], "retrieve")
            return preceding in completed
        return True

    def delta_y(self):
        state = self._variable
        commands = []
        for name in tuple(state.pending):
            stage = next(stage for stage in STAGES if (name, stage) not in state.completed)
            command = (name, stage)
            if not self._eligible(name, stage, state.completed):
                continue
            if state.manager.request(name, command, self.sweeps[command]):
                continue
            state.pending.remove(name)
            commands.append(PortValue(f"!{name}_path", (command, self.jobs[command].path)))
        self.phase = "Waiting"
        return commands

    def delta_x(self, event):
        if event is None or event.port == "?stop":
            return super().delta_x(event)
        state = self._variable
        name, kind = event.port[1:].split("_")
        command = event.value[0]
        if command is None:
            return False
        occupancy = self._occupancy(name, event.value[-1])
        if kind == "stopped":
            state.manager.report_stopped(name, command, occupancy)
        else:
            released = event.value[1] if kind == "waypoint" else len(self.sweeps[command])
            state.manager.report_progress(name, command, released, occupancy)
            if kind == "done":
                state.completed.add(command)
                if command[1] != "return" and not state.halted:
                    state.pending.append(name)
        if state.pending and not state.halted:
            self.phase = "Dispatch"
            return True
        return False


class TriangleCell(CoupledDEVS):
    """Dispatch staggered paths and expose each arm's completion and stop events."""

    def __init__(self, controller=None):
        super().__init__("ABB triangle")
        self.controller = controller
        dispatcher = controller if controller is not None else DEVSph("Dispatcher")
        if controller is None:
            dispatcher.add_phase("A", 0, initial=True)
            dispatcher.add_phase("B", .35)
            dispatcher.add_phase("C", .35)
            dispatcher.add_phase("Dispatched", inf)
        self.robots = []
        self.add_components(dispatcher)
        self.add_input_ports("?stop")
        if controller is not None:
            self.add_couple((self, "?stop"), (controller, "?stop"))
        for index, (name, successor) in enumerate(zip("ABC", ("B", "C", "Dispatched"))):
            points = arm_path(index) if controller is None else controller.paths[name]
            arm = JointRobot(name, points[0][1], SPEED_LIMITS,
                             acceleration_limits=SIM_ACCELERATION_LIMITS,
                             report_waypoints=controller is not None)
            self.robots.append(arm)
            self.add_components(arm)
            if controller is None:
                launch = f"!dispatch_{name}"
                dispatcher.add_output_ports(launch)
                dispatcher.add_internal_transition(name, successor, output=PortValue(launch, (name, points)))
            else:
                launch = f"!{name}_path"
                self.add_output_ports(f"!{name}_admitted")
                self.add_couple((controller, launch), (self, f"!{name}_admitted"))
            self.add_couple((dispatcher, launch), (arm, "?path"))
            self.add_couple((self, "?stop"), (arm, "?stop"))
            for event in ("done", "stopped"):
                port = f"!{name}_{event}"
                self.add_output_ports(port)
                self.add_couple((arm, f"!{event}"), (self, port))
            if controller is not None:
                for event in ("waypoint", "done", "stopped"):
                    self.add_couple((arm, f"!{event}"), (controller, f"?{name}_{event}"))
                if controller.inspection:
                    self.add_output_ports(f"!{name}_waypoint")
                    self.add_couple((arm, "!waypoint"), (self, f"!{name}_waypoint"))


def arm_collision_query(placements, joints, local_boxes, *, payload=False):
    """Build a reusable OBB query for one synchronized fleet pose."""
    part_names = [name for name, _, _ in (*local_boxes, *tool_boxes(payload))]
    arm_parts = [[(index, name) for name in part_names] for index in range(len(placements))]
    detector = CollisionDetector(
        (part for parts in arm_parts for part in parts),
        exclude=(pair for parts in arm_parts for pair in combinations(parts, 2)),
    )

    def contacts(poses):
        regions = {
            (index, name): region
            for index, (base, pose) in enumerate(zip(placements, poses, strict=True))
            for name, region in robot_boxes(base, pose, joints, local_boxes, payload=payload)
        }
        return [(*left, *right) for left, right in detector.detect(regions)]

    return contacts


def replay(spacing=1.10, stop_at=None, sample_rate=50, *, reserved=False, inspection=False, stacking=False):
    """Record poses, coupled outputs and link-pair overlaps at samples and events."""
    if not isfinite(spacing) or spacing <= 0 or not isfinite(sample_rate) or sample_rate <= 0:
        raise ValueError("Spacing and sample rate must be positive and finite.")
    if stop_at is not None and (not isfinite(stop_at) or stop_at < 0):
        raise ValueError("Stop time must be nonnegative and finite.")
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    joints = geometry["joints"]
    local_boxes = local_link_boxes(geometry)
    placements = bases(spacing)
    payload = inspection or stacking
    contacts = arm_collision_query(placements, joints, local_boxes, payload=payload)
    if stacking:
        controller = StackController(placements, joints, local_boxes)
    elif reserved or inspection:
        controller = ReservationController(placements, joints, local_boxes, inspection=inspection)
    else:
        controller = None
    cell = TriangleCell(controller)
    cell.set_init_total_state(0)
    frames = []
    outputs = []
    events = []
    tick = 0
    while True:
        time = min(cell.tNext, tick / sample_rate, stop_at if stop_at is not None else inf)
        if time in (cell.tNext, stop_at):
            events.append(time)
        if time == stop_at:
            cell.Delta_x(PortValue("?stop"), time)
            stop_at = None
        while cell.tNext == time:
            for output in cell.Delta_y(time):
                if output.port.endswith("_waypoint"):
                    mark = controller.milestone(*output.value[:2])
                    if mark is not None:
                        outputs.append((time, output.port.replace("waypoint", mark)))
                else:
                    outputs.append((time, output.port))
        poses = [robot.joint_angles(time) for robot in cell.robots]
        waiting = controller.waiting if controller is not None else ()
        phases = tuple("Waiting" if robot.name in waiting else robot.phase for robot in cell.robots)
        frames.append((time, poses, phases, contacts(poses)))
        if cell.tNext == inf and stop_at is None:
            break
        if time == tick / sample_rate:
            tick += 1
    return frames, outputs, events
