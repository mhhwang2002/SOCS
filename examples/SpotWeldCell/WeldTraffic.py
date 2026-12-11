"""Replay planned weld paths through FIFO traffic admission and coupled DEVS."""

from argparse import ArgumentParser, BooleanOptionalAction
from collections import deque
from dataclasses import dataclass, replace
from importlib.util import find_spec
from itertools import combinations, pairwise, product
from math import inf, isfinite
from time import perf_counter

from socs.devs import CollisionCheckingCoupledDEVS, DEVSph
from socs.devs.TESBase import PortValue
from socs.spatial import Sweep
from socs.spatial.sweep import any_sweep_intersection

from .ClearWeldPlan import clear_plan, opening_pair, repair_transfers, transfer_samples
from .MultiRobotPathPlanner import MultiRobotPathPlanner, occupancy, timed_transfer
from .WeldPointPlanner import EDGES, FRAME_INTERVAL, JAW_STEPS, WELD_DWELL_STEPS, WeldPointPlanner, sweeps_intersect
from .WeldSweptGeometry import WeldPolyhedralSweeper
from .abb_space_time import JOINT_LIMITS
from ..MultiArmCell.coupled_rrt import rrt_connect


COLLISION_SAMPLE_TICKS = .25  # A quarter of the 20 ms motion tick.


@dataclass(frozen=True)
class Command:
    robot: str
    index: int
    label: str
    frames: tuple[Sweep, ...]
    targets: tuple[tuple[tuple[float, ...], float], ...]
    barriers: tuple[int, ...] = ()

    @property
    def duration(self):
        return len(self.frames) - 1


@dataclass(frozen=True)
class ActiveCommand:
    command: Command
    start: int

    def occupancy(self, tick):
        return self.command.frames[min(tick - self.start, self.command.duration)]

    def remaining_stage(self, tick):
        """Return the occupancy samples through the next synchronization boundary."""
        offset = tick - self.start
        command = self.command
        end = next(boundary for boundary in (*command.barriers, command.duration) if boundary > offset)
        frames = command.frames[offset:end + 1]
        moving = any(target != command.targets[offset] for target in command.targets[offset + 1:end + 1])
        return (frames, True) if moving else (frames[:1], False)


class WeldPointTrafficManager:
    """FIFO among admissible requests, checking timed occupancy and parked tails."""

    def __init__(self, paths, reroute=None, paired_reroute=None):
        self.paths = paths
        self.reroute = reroute
        self.paired_reroute = paired_reroute
        self.queue = deque((commands[0], 0) for commands in paths.values())
        self.parked = {robot: commands[0].frames[0] for robot, commands in paths.items()}
        self.active = {}
        self.wait = dict.fromkeys(paths, 0)
        self.completed = {}
        self.finished_index = dict.fromkeys(paths, -1)
        self._home_dependencies = {}
        self.log = []
        self.executed = []
        self.collision_samples = []
        self.recovery_seconds = 0.

    def admit(self, command, ready, tick, kind):
        request = ActiveCommand(command, tick)
        self.active[command.robot] = request
        self.executed.append(request)
        self.wait[command.robot] += tick - ready
        self.log.append((tick, command.robot, command.label, kind, ()))

    def blockers(self, request):
        for robot in self.paths:
            if robot == request.command.robot:
                continue
            other = self.active.get(robot)
            end = request.start + request.command.duration
            if other is not None:
                end = max(end, other.start + other.command.duration)
            pairs = ((request.occupancy(tick),
                      self.parked[robot] if other is None else other.occupancy(tick))
                     for tick in range(request.start, end + 1))
            if any_sweep_intersection(pairs, intersects=sweeps_intersect):
                yield robot

    def dispatch(self, tick):
        # TESEnginBase represents integral command times as floats.
        if tick != int(tick):
            raise ValueError("Weld commands must be dispatched on a motion tick")
        tick = int(tick)
        # A blocked head may yield to a younger request that can vacate its pose.
        self.queue = deque(sorted(self.queue, key=lambda pending: (pending[1], pending[0].robot)))
        for _ in range(len(self.queue)):
            command, ready = self.queue.popleft()
            request = ActiveCommand(command, tick)
            blocked = tuple(self.blockers(request))
            if blocked:
                self.queue.append((command, ready))
                self.log.append((tick, command.robot, command.label, "wait", blocked))
                continue
            if predecessors := self.home_predecessors(command):
                self.queue.append((command, ready))
                self.log.append((tick, command.robot, command.label, "home wait", predecessors))
                continue
            self.admit(command, ready, tick, "start")
            yield command
        attempted_single = set()
        if not self.active and self.paired_reroute is not None:
            for first, second in combinations(tuple(self.queue), 2):
                commands = first[0], second[0]
                if any(self.home_predecessors(command) for command in commands):
                    continue
                names = {command.robot for command in commands}
                if len(self.paths) > 2 and any(
                    other.robot not in self.blockers(ActiveCommand(command, tick))
                    for command, other in (commands, commands[::-1])
                ):
                    continue
                if len(self.paths) > 2 and self.reroute is not None and any(
                    command.label.startswith("weld ") for command in commands
                ):
                    # Keep the welder in place when its blocker can yield alone.
                    for entry in (first, second):
                        original, _ = entry
                        if original.label.startswith("weld ") or original.robot in attempted_single:
                            continue
                        attempted_single.add(original.robot)
                        if replacement := self.try_single(entry, tick):
                            yield replacement
                            return
                parked = tuple(sweep for name, sweep in self.parked.items() if name not in names)
                started = perf_counter()
                if len(self.paths) == 2:
                    pair = self.paired_reroute(commands, self.can_resume)
                else:
                    pair = self.paired_reroute(commands, self.can_resume, parked)
                self.recovery_seconds += perf_counter() - started
                if pair is None:
                    continue
                # Commit both at the same tick before forwarding either command.
                self.queue.remove(first)
                self.queue.remove(second)
                ready_ticks = {item.robot: ready for item, ready in (first, second)}
                for command in pair:
                    self.admit(command, ready_ticks[command.robot], tick, "paired reroute")
                yield from pair
                return
        if not self.active and self.reroute is not None:
            # Try a detour in FIFO order while every other robot stays parked.
            for entry in tuple(self.queue):
                original, _ = entry
                if original.robot in attempted_single or self.home_predecessors(original):
                    continue
                if command := self.try_single(entry, tick):
                    yield command
                    break

    def try_single(self, entry, tick):
        original, ready = entry
        parked = tuple(sweep for robot, sweep in self.parked.items() if robot != original.robot)
        started = perf_counter()
        replacement = self.reroute(original, parked)
        self.recovery_seconds += perf_counter() - started
        if replacement is None or any(self.blockers(ActiveCommand(replacement, tick))):
            return None
        self.queue.remove(entry)
        self.admit(replacement, ready, tick, "reroute")
        return replacement

    def home_dependencies(self, robot):
        """Find welding work that must precede permanent occupancy of this home."""
        if robot not in self._home_dependencies:
            home = self.paths[robot][-1].frames[-1]
            dependencies = []
            for other, commands in self.paths.items():
                if other == robot:
                    continue
                for command in reversed(commands[:-1]):
                    if any_sweep_intersection(product(command.frames, (home,)), intersects=sweeps_intersect):
                        dependencies.append((other, command.index))
                        break
            self._home_dependencies[robot] = tuple(dependencies)
        return self._home_dependencies[robot]

    def home_predecessors(self, command):
        if len(self.paths) <= 2 or self.reroute is None or command.index != len(self.paths[command.robot]) - 1:
            return ()
        return tuple(other for other, index in self.home_dependencies(command.robot)
                     if self.finished_index[other] < index)

    def can_resume(self, commands):
        """Require the paired rejoin to finish both routes or permit a next command."""
        unfinished = False
        for command, other in (commands, commands[::-1]):
            following = command.index + 1
            if following == len(self.paths[command.robot]):
                continue
            unfinished = True
            held = (other.frames[-1], *(sweep for name, sweep in self.parked.items()
                                        if name not in (command.robot, other.robot)))
            if not any_sweep_intersection(
                product(self.paths[command.robot][following].frames, held), intersects=sweeps_intersect
            ):
                return True
        return not unfinished

    def release(self, command, tick):
        request = self.active[command.robot]
        if request.command is not command or tick != request.start + command.duration:
            raise ValueError("Robot completion does not match the active command")
        del self.active[command.robot]
        self.finished_index[command.robot] = command.index
        self.parked[command.robot] = command.frames[-1]
        self.log.append((tick, command.robot, command.label, "done", ()))
        following = command.index + 1
        if following == len(self.paths[command.robot]):
            self.completed[command.robot] = tick
        else:
            self.queue.append((self.paths[command.robot][following], tick))


class WeldDEVSController(DEVSph):
    """Forward approved commands and release them on robot completion ports."""

    def __init__(self, paths, reroute, paired_reroute):
        super().__init__("Weld controller")
        self.paths = paths
        self.reroute = reroute
        self.paired_reroute = paired_reroute
        self.add_input_ports("?done", "?checkpoint")
        self.add_output_ports(*(f"!{robot}" for robot in paths))
        self.add_output_ports(*(f"!resume_{robot}" for robot in paths))

    def set_initial_state(self):
        self.traffic = WeldPointTrafficManager(self.paths, self.reroute, self.paired_reroute)
        self.checkpoints = {}
        self.set_state(("Dispatch", {}))

    def tau(self):
        return 0 if self.phase in ("Dispatch", "Resume") else inf

    def delta_y(self):
        if self.phase == "Resume":
            self.phase = "Waiting"
            signals = tuple(PortValue(f"!resume_{robot}", checkpoint)
                            for robot, checkpoint in self.checkpoints.items())
            self.checkpoints.clear()
            return signals
        self.phase = "Waiting"
        if any(item.start + item.command.duration == self.tNow for item in self.traffic.active.values()):
            return ()  # Consume all same-tick completion reports before dispatch.
        return tuple(PortValue(f"!{command.robot}", command)
                     for command in self.traffic.dispatch(self.tNow))

    def delta_x(self, event):
        if event is None:
            return False
        if event.port == "?checkpoint":
            command, checkpoint = event.value
            if (self.traffic.active[command.robot].command is not command
                    or command.robot in self.checkpoints):
                raise ValueError("Invalid swept-stage completion report")
            self.checkpoints[command.robot] = checkpoint
            participants = {robot for robot, active in self.traffic.active.items() if active.command.barriers}
            if self.checkpoints.keys() == participants:
                if len(set(self.checkpoints.values())) != 1:
                    raise ValueError("Coupled swept stages reached different boundaries")
                self.phase = "Resume"
                return True
            return False
        self.traffic.release(event.value, self.tNow)
        self.phase = "Dispatch"
        return True


class TimedWeldRobot(DEVSph):
    """Execute a timed trajectory command in the simulated tick clock."""

    def __init__(self, name, initial_pose, *, stop_on_collision=False):
        super().__init__(name)
        self.initial_pose = initial_pose
        self.stop_on_collision = stop_on_collision
        self.add_input_ports("?path", "?resume", "?collided")
        self.add_output_ports("!done", "!checkpoint")

    def set_initial_state(self):
        self.set_state(("Idle", {"command": None, "pose": self.initial_pose, "barrier": 0,
                                 "elapsed": 0, "started": 0, "last_collision": None}))

    def pose_at(self, tick):
        state = self._variable
        if self.phase != "Moving":
            return state.pose
        command = state.command
        progress = state.elapsed + tick - state.started
        index = min(int(progress), command.duration)
        before, closure = command.targets[index]
        if index == command.duration:
            return before, closure
        after, end = command.targets[index + 1]
        fraction = progress - index
        return (tuple(a + (b - a) * fraction for a, b in zip(before, after, strict=True)),
                closure + (end - closure) * fraction)

    def tau(self):
        if self.phase != "Moving":
            return inf
        state = self._variable
        boundaries = (*state.command.barriers, state.command.duration)
        return boundaries[state.barrier] - state.elapsed

    def delta_x(self, event):
        if event is None:
            return False
        if event.port == "?collided":
            self._variable.last_collision = self.tNow, event.value
            if not self.stop_on_collision or self.phase == "Collided":
                return False
            self._variable.pose = self.pose_at(self.tNow)
            self._variable.command = None
            self.phase = "Collided"
            return True
        if event.port == "?resume":
            if self.phase != "Checkpoint" or event.value != self._variable.elapsed:
                raise ValueError("Resume requires a matching swept-stage boundary")
            self.phase = "Moving"
            self._variable.started = self.tNow
            return True
        if self.phase != "Idle":
            raise ValueError("The robot already has a running command")
        if self._variable.pose is not None and event.value.targets[0] != self._variable.pose:
            raise ValueError("Path must start at the last reported robot pose")
        self._variable.command = event.value
        self._variable.started = self.tNow
        self._variable.barrier = self._variable.elapsed = 0
        self.phase = "Moving"
        return True

    def delta_y(self):
        command = self._variable.command
        if self._variable.barrier < len(command.barriers):
            checkpoint = command.barriers[self._variable.barrier]
            self._variable.barrier += 1
            self._variable.elapsed = checkpoint
            self._variable.pose = command.targets[checkpoint]
            self.phase = "Checkpoint"
            return PortValue("!checkpoint", (command, checkpoint))
        self._variable.command = None
        self._variable.pose = command.targets[-1]
        self.phase = "Idle"
        return PortValue("!done", command)


class WeldCell(CollisionCheckingCoupledDEVS):
    def __init__(self, paths, reroute, paired_reroute, *, arms=(), collision_check=False, stop_on_collision=False):
        super().__init__("A/D welding cell", collision_check=collision_check)
        self.arms = {arm.edge.name: arm for arm in arms}
        if collision_check and self.arms.keys() != paths.keys():
            raise ValueError("Collision checking requires arm geometry for each command path")
        self.robots = {}
        self.controller = WeldDEVSController(paths, reroute, paired_reroute)
        self.add_components(self.controller)
        for name, commands in paths.items():
            robot = TimedWeldRobot(name, commands[0].targets[0], stop_on_collision=stop_on_collision)
            self.robots[name] = robot
            self.add_components(robot)
            self.add_couple((self.controller, f"!{name}"), (robot, "?path"))
            self.add_couple((self.controller, f"!resume_{name}"), (robot, "?resume"))
            self.add_couple((robot, "!done"), (self.controller, "?done"))
            self.add_couple((robot, "!checkpoint"), (self.controller, "?checkpoint"))

    def collision_pairs(self, t):
        poses = [(robot, occupancy(self.arms[name], *robot.pose_at(t))) for name, robot in self.robots.items()]
        for i, (robot, occupied) in enumerate(poses):
            for other, sweep in poses[i + 1:]:
                if sweeps_intersect(occupied, sweep):
                    yield robot, other


def command_paths(arm, order, postures, movements):
    commands = []
    robot = arm.edge.name
    sweeper = WeldPolyhedralSweeper(arm)

    def checked_frames(targets, label, *, welding=False):
        for (start, before), (end, after) in pairwise(targets):
            if not sweeper.fixture_clear(start, end, before, after, welding=welding):
                raise RuntimeError(f"Robot {robot}, {label}: cannot certify fixture clearance")
        return tuple(occupancy(arm, joints, closure) for joints, closure in targets)

    for i, movement in enumerate(movements):
        targets = tuple((joints, 0.) for joints in timed_transfer(movement))
        label = f"transfer to {order[i] + 1}" if i < len(order) else "return home"
        frames = checked_frames(targets, label)
        commands.append(Command(robot, len(commands), label, frames, targets))
        if i < len(order):
            close = arm.close_motion(postures[i])
            closing = tuple((joints, step / JAW_STEPS) for step, joints in enumerate(close))
            targets = (*closing, *([closing[-1]] * WELD_DWELL_STEPS), *reversed(closing[:-1]))
            label = f"weld {order[i] + 1}"
            weld = checked_frames(targets, label, welding=True)
            commands.append(Command(robot, len(commands), label, weld, targets))
    return tuple(commands)


def run(paths, reroute=None, paired_reroute=None, *, arms=(), collision_check=False):
    cell = WeldCell(paths, reroute, paired_reroute, arms=arms, collision_check=collision_check)
    cell.set_init_total_state(0)
    traffic = cell.controller.traffic
    sample = 0 if collision_check else inf
    while cell.tNext < inf:
        tick = min(cell.tNext, sample)
        while cell.tNext == tick:
            cell.Delta_y(cell.tNext)
        if sample == tick:
            cell.Delta_x(None, tick)
            if cell.active_contacts:
                traffic.collision_samples.append(tick)
            sample += COLLISION_SAMPLE_TICKS
    return traffic


def replay_commands(paths, executed):
    """Reconstruct the per-tick targets actually sent, including stationary waits."""
    tracks = {robot: [commands[0].targets[0]] for robot, commands in paths.items()}
    for active in executed:
        track = tracks[active.command.robot]
        if len(track) - 1 > active.start or track[-1] != active.command.targets[0]:
            raise ValueError("Executed commands overlap or have a discontinuous endpoint")
        track.extend([track[-1]] * (active.start + 1 - len(track)))
        track.extend(active.command.targets[1:])
    return tracks


def collision_highlights(collisions):
    """Hold each diagnostic highlight for 0.2 s so even a brief contact is visible."""
    return frozenset(frame for tick in collisions for frame in range(round(tick), round(tick) + 10))


@dataclass(frozen=True)
class UncontrolledReplay:
    executed: tuple[ActiveCommand, ...]
    completed: dict[str, int]


def uncontrolled_replay(paths):
    executed = []
    completed = {}
    for robot, commands in paths.items():
        tick = 0
        for command in commands:
            executed.append(ActiveCommand(command, tick))
            tick += command.duration
        completed[robot] = tick
    return UncontrolledReplay(tuple(executed), completed)


def replay_overlaps(arms, tracks):
    def sample(track, tick):
        index = min(int(tick), len(track) - 1)
        after = min(index + 1, len(track) - 1)
        joints, jaw = track[index]
        next_joints, next_jaw = track[after]
        fraction = tick - int(tick)
        return (tuple(a + (b - a) * fraction for a, b in zip(joints, next_joints, strict=True)),
                jaw + (next_jaw - jaw) * fraction)

    last = max(map(len, tracks.values())) - 1
    overlaps = []
    for step in range(round(last / COLLISION_SAMPLE_TICKS) + 1):
        tick = step * COLLISION_SAMPLE_TICKS
        poses = [occupancy(arm, *sample(tracks[arm.edge.name], tick)) for arm in arms]
        if any_sweep_intersection(combinations(poses, 2), intersects=sweeps_intersect):
            overlaps.append(tick)
    return overlaps


def show_replay(arms, tracks, traffic, method, collisions, *, show_sweeps=False):
    highlights = collision_highlights(collisions)
    if find_spec("panda3d") is not None:
        from .WeldReplay import animate_traffic

        animate_traffic(arms, tracks, traffic, method, highlights=highlights, show_sweeps=show_sweeps)
    else:
        from .WeldBrowserReplay import animate_browser

        animate_browser(arms, tracks, traffic, method, highlights=highlights)


def build_experiment(method, reduction_mm=10.):
    arms = opening_pair(reduction_mm / 1000)
    lists = []
    for arm in arms:
        forward = tuple(order for order, _ in arm.order_candidates)
        lists.append(tuple(dict.fromkeys((*forward, *(order[::-1] for order in forward)))))
    result = clear_plan(arms, product(*lists))
    if result is None:
        raise RuntimeError("No clear weld-operation plan")
    _, plans = result
    paths = {}
    geometry = {}
    for arm, (order, postures) in zip(arms, plans, strict=True):
        moves, _ = repair_transfers(arm, postures)
        paths[arm.edge.name] = command_paths(arm, order, postures, moves)
        geometry[arm.edge.name] = arm, moves

    return arms, paths, MultiRobotPathPlanner(geometry, method)


def build_four_robot_baseline():
    arms = tuple(map(WeldPointPlanner, EDGES))
    paths = {}
    geometry = {}
    for arm in arms:
        sweeper = WeldPolyhedralSweeper(arm)
        excluded = frozenset(posture for layer in arm.layers for posture in layer
                             if not sweeper.fixture_clear(posture.joints, posture.joints, 0., 0.))
        _, candidates, _ = arm.plan(excluded=excluded)
        if not candidates:
            raise RuntimeError(f"{arm.edge.name}: no complete weld plan")
        for order, _, _, path in sorted(candidates, key=lambda candidate: candidate[2]):
            postures = tuple(posture for _, posture in path[:-1])
            try:
                movements, _ = repair_transfers(arm, postures)
                paths[arm.edge.name] = command_paths(arm, order, postures, movements)
                geometry[arm.edge.name] = arm, movements
            except RuntimeError as error:
                failure = error
            else:
                break
        else:
            raise RuntimeError(f"{arm.edge.name}: no continuously fixture-clear weld plan") from failure
    return arms, paths, geometry


def add_waiting_pose(paths, geometry):
    """Find a clear place for C to wait between its last weld and original home."""
    arm, _ = geometry["C"]
    home = paths["C"][-1]
    start, goal = home.targets[0][0], home.targets[-1][0]
    sweeper = WeldPolyhedralSweeper(arm)
    other_frames = tuple(dict.fromkeys(frame for name, commands in paths.items() if name != "C"
                                      for command in commands for frame in command.frames))
    x, y, z = arm.edge.end_home

    def fixture_clear(a, b):
        return all(sweeper.fixture_clear(p, q) for p, q in pairwise(transfer_samples(a, b, .02)))

    def command_for(label, index, path):
        targets = tuple((pose, 0.) for pose in timed_transfer(path))
        return replace(home, index=index, label=label, targets=targets,
                       frames=tuple(occupancy(arm, *target) for target in targets))

    points = product((x + .14, x + .24, x + .34, x), (y - .16, y - .30, y - .44), (z, z - .14, z + .14))
    for point in points:
        for pose in arm.edge.angle_solutions(point):
            parked = occupancy(arm, pose, 0.)
            if not fixture_clear(pose, pose) or any(sweeps_intersect(frame, parked) for frame in other_frames):
                continue
            try:
                outbound = rrt_connect(start, pose, fixture_clear, limits=JOINT_LIMITS)
                inbound = rrt_connect(pose, goal, fixture_clear, limits=JOINT_LIMITS)
            except (ValueError, RuntimeError):
                continue
            paths["C"] = (*paths["C"][:-1], command_for("move to waiting pose", home.index, outbound),
                          command_for(home.label, home.index + 1, inbound))
            return
    raise RuntimeError("Robot C: no clear waiting pose found")


def main():
    parser = ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--fifo-only", action="store_true", help="Disable deadlock recovery.")
    mode.add_argument("--single-detour", action="store_true", help="Use the single-arm RRT baseline.")
    mode.add_argument("--sweeping-rrt", action="store_true", help="Require disjoint stage sweeps (default).")
    mode.add_argument("--timed-rrt", action="store_true", help="Search with independent robot timing on each edge.")
    mode.add_argument("--before", action="store_true", help="Replay simultaneous departure without traffic control.")
    parser.add_argument("--animate", action="store_true", help="Open a detailed 3D replay in Panda3D or the browser.")
    parser.add_argument("--show-sweeps", action="store_true",
                        help="Show remaining command occupancy in the Panda3D replay.")
    parser.add_argument("--four-robots", action="store_true", help="Use the original A–B–C–D layout.")
    parser.add_argument("--reduction-mm", type=float,
                        help="Reduce the opening height symmetrically by this many millimetres (default: 10).")
    parser.add_argument("--collision-check", action=BooleanOptionalAction, default=True,
                        help="Check the replay every 5 ms and highlight collisions (default: enabled).")
    args = parser.parse_args()
    if args.show_sweeps and (not args.animate or args.before or find_spec("panda3d") is None):
        parser.error("--show-sweeps requires Panda3D, --animate, and a traffic-control mode")
    if args.reduction_mm is not None and (not isfinite(args.reduction_mm) or not 0 <= args.reduction_mm < 620):
        parser.error("--reduction-mm must be finite and in [0, 620)")
    method = "timed" if args.timed_rrt else "sweeping"
    if args.four_robots:
        if args.reduction_mm is not None or args.timed_rrt:
            parser.error("--four-robots uses the original opening and supports swept detours")
        arms, paths, geometry = build_four_robot_baseline()
        planner = MultiRobotPathPlanner(geometry, method)
        if args.fifo_only:
            method = "fifo"
        elif not args.before:
            add_waiting_pose(paths, geometry)
    else:
        arms, paths, planner = build_experiment(method, 10. if args.reduction_mm is None else args.reduction_mm)
    if args.before:
        replay = uncontrolled_replay(paths)
        tracks = replay_commands(paths, replay.executed)
        collisions = replay_overlaps(arms, tracks) if args.collision_check else ()
        if args.collision_check:
            print(f"Before: {len(collisions)} overlapping samples at 5 ms intervals.", flush=True)
        if args.animate:
            show_replay(arms, tracks, replay, "before", collisions)
        return 0
    traffic = run(paths, None if args.fifo_only else planner.single,
                  None if args.fifo_only or args.single_detour else planner.paired,
                  arms=arms, collision_check=args.collision_check)
    for tick, robot, label, event, blockers in traffic.log:
        if event == "wait":
            print(f"{tick * FRAME_INTERVAL:6.2f} s  {robot} waits: {label} (blocked by {', '.join(blockers)})")
        elif event == "home wait":
            print(f"{tick * FRAME_INTERVAL:6.2f} s  {robot} holds home return for {', '.join(blockers)}")
        elif event in ("reroute", "paired reroute"):
            names = {"sweeping": "CoupledSweepingRRT", "timed": "CoupledTimedRRT"}
            name = names[method] if event == "paired reroute" else "single-arm RRT"
            print(f"{tick * FRAME_INTERVAL:6.2f} s  {robot} starts with {name} detour: {label}")
    for robot in paths:
        done = traffic.completed.get(robot)
        status = "blocked" if done is None else f"home at {done * FRAME_INTERVAL:.2f} s"
        if args.four_robots:
            welds = [command for command in paths[robot] if command.label.startswith("weld ")]
            finished = sum(command.index <= traffic.finished_index[robot] for command in welds)
            status = f"{finished}/{len(welds)} welds, {status}"
        print(f"{robot}: {status}, queue wait {traffic.wait[robot] * FRAME_INTERVAL:.2f} s")
    if len(traffic.completed) != len(paths):
        print("Deadlock: no further command can be admitted.")
        if not args.fifo_only:
            print("No detour was found under the configured recovery limits.")
        if args.show_sweeps or (args.four_robots and args.animate):
            show_replay(arms, replay_commands(paths, traffic.executed), traffic, method,
                        traffic.collision_samples, show_sweeps=args.show_sweeps)
        return 1
    tracks = replay_commands(paths, traffic.executed)
    collisions = traffic.collision_samples
    if collisions:
        print(f"Interpolated replay: {len(collisions)} overlapping samples, "
              f"first at {collisions[0] * FRAME_INTERVAL:.3f} s")
    elif args.collision_check:
        print("0 inter-robot overlaps in 5 ms replay")
    else:
        print("Replay collision check disabled; traffic admission checks enabled")
    if method == "sweeping":
        barriers = sum(len(item.command.barriers) for item in traffic.executed
                       if item.command.robot == arms[0].edge.name)
        print(f"Swept-stage synchronization boundaries: {barriers}")
    makespan = max(traffic.completed.values()) * FRAME_INTERVAL
    print(f"Simulated motion makespan: {makespan:.2f} s")
    print(f"Deadlock planning wall time: {traffic.recovery_seconds:.2f} s")
    print(f"Makespan including deadlock planning pauses: {makespan + traffic.recovery_seconds:.2f} s")
    if args.animate:
        show_replay(arms, tracks, traffic, method, collisions, show_sweeps=args.show_sweeps)
    return int(bool(collisions))


if __name__ == "__main__":
    raise SystemExit(main())
