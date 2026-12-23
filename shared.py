from dataclasses import dataclass
from math import inf,isfinite,ceil
from itertools import pairwise,combinations,product
from types import SimpleNamespace
import numpy as np
from socs.devs import CoupledDEVS, DEVSph
from socs.devs.TESBase import PortValue
from socs.planning import MotionCompleted, UntimedWaypoint
from socs.robots.serial_arm.traffic_controller import MultiRobotDEVSController, PointPassed
from socs.spatial import Sweep
from socs.spatial.polyhedral_sweep import DIRECTIONS
JOINT_TOLERANCE_RAD=1e-5

def same_weld_pose(a, b):
    """Compare command boundaries without quantizing collision geometry."""
    left, right = (a[0], b[0])
    return a[1] == b[1] and len(left) == len(right) and all((abs(x - y) <= JOINT_TOLERANCE_RAD for x, y in zip(left, right)))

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

class TimedWeldRobot(DEVSph):
    """Execute a timed trajectory command in the simulated tick clock."""

    def __init__(self, name, initial_pose, *, stop_on_collision=False):
        super().__init__(name)
        self.initial_pose = initial_pose
        self.stop_on_collision = stop_on_collision
        self.add_input_ports('?path', '?resume', '?collided')
        self.add_output_ports('!done', '!checkpoint')

    def set_initial_state(self):
        self.set_state(('Idle', {'command': None, 'pose': self.initial_pose, 'barrier': 0, 'elapsed': 0, 'started': 0, 'last_collision': None}))

    def pose_at(self, tick):
        state = self._variable
        if self.phase != 'Moving':
            return state.pose
        command = state.command
        progress = state.elapsed + tick - state.started
        index = min(int(progress), command.duration)
        before, closure = command.targets[index]
        if index == command.duration:
            return (before, closure)
        after, end = command.targets[index + 1]
        fraction = progress - index
        return (tuple((a + (b - a) * fraction for a, b in zip(before, after, strict=True))), closure + (end - closure) * fraction)

    def tau(self):
        if self.phase != 'Moving':
            return inf
        state = self._variable
        boundaries = (*state.command.barriers, state.command.duration)
        return boundaries[state.barrier] - state.elapsed

    def delta_x(self, event):
        if event is None:
            return False
        if event.port == '?collided':
            self._variable.last_collision = (self.tNow, event.value)
            if not self.stop_on_collision or self.phase == 'Collided':
                return False
            self._variable.pose = self.pose_at(self.tNow)
            self._variable.command = None
            self.phase = 'Collided'
            return True
        if event.port == '?resume':
            if self.phase != 'Checkpoint' or event.value != self._variable.elapsed:
                raise ValueError('Resume requires a matching swept-stage boundary')
            self.phase = 'Moving'
            self._variable.started = self.tNow
            return True
        if self.phase != 'Idle':
            raise ValueError('The robot already has a running command')
        if self._variable.pose is not None and (not same_weld_pose(event.value.targets[0], self._variable.pose)):
            raise ValueError('Path must start at the last reported robot pose')
        self._variable.command = event.value
        self._variable.started = self.tNow
        self._variable.barrier = self._variable.elapsed = 0
        self.phase = 'Moving'
        return True

    def delta_y(self):
        command = self._variable.command
        if self._variable.barrier < len(command.barriers):
            checkpoint = command.barriers[self._variable.barrier]
            self._variable.barrier += 1
            self._variable.elapsed = checkpoint
            self._variable.pose = command.targets[checkpoint]
            self.phase = 'Checkpoint'
            return PortValue('!checkpoint', (command, checkpoint))
        self._variable.command = None
        self._variable.pose = command.targets[-1]
        self.phase = 'Idle'
        return PortValue('!done', command)

class WeldArm(TimedWeldRobot):
    """One controller block per full transfer or close/dwell/reopen operation."""

    def __init__(self, name, index, commands, passages=()):
        super().__init__(name, commands[0].targets[0], stop_on_collision=True)
        self.controller_index = index
        self.commands = commands
        if any((c.barriers for c in commands)):
            raise ValueError('WeldArm uses non-stopping VCPs, not blocking checkpoint commands.')
        self.offsets = {}
        for point in passages:
            if point.robot != index:
                continue
            if not isinstance(point.offset, int) or not 0 <= point.start < len(commands) or (not 0 < point.offset < commands[point.start].duration):
                raise ValueError('VCP must be inside the motion.')
            self.offsets.setdefault(point.start, set()).add(point.offset)
        self.add_input_ports('?route', '?grant', '?stop')
        self.add_output_ports('!motion_completed', '!point_passed')

    def tau(self):
        if self.phase == 'Ready':
            return 0
        v = self._variable
        if self.phase == 'Moving' and v.upcoming:
            return min(super().tau(), v.upcoming[0] - v.elapsed)
        return super().tau()

    def delta_x(self, event):
        v = self._variable
        if event.port == '?route':
            v.run, v.index = (event.value[0], 0)
            self.phase = 'Ready'
            return True
        if event.port == '?grant':
            if event.value != (v.run, v.index):
                raise ValueError('Grant for wrong weld block')
            v.upcoming = sorted(self.offsets.get(v.index, ()))
            return super().delta_x(PortValue('?path', self.commands[v.index]))
        if event.port == '?stop':
            return super().delta_x(PortValue('?collided', 'stop'))
        return super().delta_x(event)

    def delta_y(self):
        v = self._variable
        if self.phase == 'Moving' and v.upcoming:
            offset = v.upcoming.pop(0)
            v.elapsed, v.started = (offset, self.tNow)
            v.pose = v.command.targets[offset]
            signal = PointPassed(self.controller_index, v.index, offset)
            return PortValue('!point_passed', (v.run, signal))
        if self.phase == 'Ready':
            self.phase = 'Idle'
        else:
            super().delta_y()
            v.index += 1
        signal = MotionCompleted(self.controller_index, v.index)
        return PortValue('!motion_completed', (v.run, signal))

def execute(paths, trace, *, passages=(), releases=None):
    names = tuple(paths)
    routes = [tuple((UntimedWaypoint(c.targets[0][0]) for c in commands)) + (UntimedWaypoint(commands[-1].targets[-1][0]),) for commands in paths.values()]
    releases = releases or {}

    def signal(s, j, r, i):
        tick = releases.get((s, j, r, i))
        if tick is not None:
            return PointPassed(names.index(s), j, tick)
        return MotionCompleted(names.index(s), j + 1)
    deps = {(names.index(r), i): [signal(s, j, r, i) for s, j in needs] for r, i, _, _, needs in trace}
    controller = MultiRobotDEVSController(routes, ''.join(names), prerequisites=deps, passages=passages)
    cell = CoupledDEVS('weld')
    robots = [WeldArm(r, i, paths[r], passages) for i, r in enumerate(names)]
    cell.add_components(controller, *robots)
    controller.connect(cell, robots)
    cell.set_init_total_state(0)
    while isfinite(cell.tNext):
        cell.Delta_y(cell.tNext)
    board = controller.roadmap
    if len(board.finished) != len(names) or board.active or board.pending:
        raise RuntimeError('Unfinished weld operations')
    for robot in robots:
        if not same_weld_pose(robot.pose_at(cell.tNow), robot.initial_pose):
            raise RuntimeError('Home mismatch')
    for r, i, t, end, _ in trace:
        job = board.job_state[controller.run, names.index(r), i]
        if (t, end) != (job['start_s'], job['done_s']):
            raise RuntimeError('DEVS and predicted schedule disagree')
    starts = {(names.index(r), i): t for r, i, t, _, _ in trace}
    expected = {(starts[p.robot, p.start] + p.offset, 'passed', p.robot, p.start, p.offset) for p in passages}
    observed = [e for e in board.history if e[1] == 'passed']
    if set(observed) != expected or len(observed) != len(expected):
        raise RuntimeError('VCP events do not match the motion clock')
    return board

def cuboid(half):
    vertices = np.asarray(list(product((-1, 1), repeat=3))) * half
    triangles = []
    for axis in range(3):
        for sign in (-1, 1):
            face = vertices[np.sign(vertices[:, axis]) == sign]
            triangles.extend(face[[[0, 1, 2], [2, 1, 3]]])
    return triangles

def samples(tr, resolution):
    yield tr.start
    for (a, b), axes in zip(pairwise(tr.times), tr.profiles):
        profiles = [getattr(p, 'travel', p) for p in axes]
        vmax = max((abs(v) for p in profiles for v in (p.entry_speed, p.cruise_speed, p.exit_speed)))
        vmax = max(vmax, getattr(axes[0], 'left_speed', 0.0), getattr(axes[0], 'right_speed', 0.0))
        n = max(1, ceil((b - a) * vmax / resolution))
        for i in range(1, n + 1):
            yield tr.position(a + (b - a) * i / n)

def evaluate(pair, targets, hit, width, stats, *, conflicts=None, vcp=None, command_keys=None):
    """Step 4. Pass a VCPPolicy to branch on in-motion events as well as arrivals.
    The winning trigger offsets are in vcp.releases and accompany the trace.
    """
    if vcp is not None:
        vcp.releases.clear()

    def expand(k):
        if k + '@H' in targets:
            yield from expand(k + 'L')
            yield (k + '@H')
            yield from expand(k + 'R')
        else:
            yield k
    robots = 'ABCD'[:len(pair)]
    keys = [[item for k in (command_keys[r] if command_keys is not None else order.sequence(r, map(int, s))) for item in expand(k)] for r, s in zip(robots, pair)]
    cmds = {r: tuple((order.Command(r, i, k, range(len(targets[k])), targets[k]) for i, k in enumerate(seq[1::2]))) for r, seq in zip(robots, keys)}
    nodes = [(r, i) for r in cmds for i in range(len(cmds[r]))]

    def schedule(edges):
        deps = {node: [] for node in nodes}
        delays = {}
        for u, v, tick in sorted(edges):
            deps[v].append(u)
            delays[u, v] = tick
        end = {}
        trace = []
        while len(end) < len(nodes):
            old = len(end)
            for r, i in nodes:
                node = (r, i)
                if node in end:
                    continue
                pred = deps[node] + ([(r, i - 1)] if i else [])
                if all((k in end for k in pred)):
                    start = max((end[k] - cmds[k[0]][k[1]].duration + delays[k, node] if (k, node) in delays else end[k] for k in pred), default=0)
                    end[node] = start + len(cmds[r][i].targets) - 1
                    trace.append((r, i, start, end[node], deps[node]))
            if len(end) == old:
                return None
        return (max(end.values()), pair, cmds, sorted(trace, key=lambda x: x[2]))

    def conflict(plan):
        intervals = []
        for r, seq in zip(robots, keys):
            spans = []
            last = 0
            for robot, i, start, end, _ in plan[3]:
                if robot != r:
                    continue
                if last < start:
                    spans.append((last, start, seq[2 * i], i - 1, i))
                spans.append((start, end, seq[2 * i + 1], i, i))
                last = end
            if last < plan[0]:
                spans.append((last, plan[0], seq[-1], len(cmds[r]) - 1, len(cmds[r])))
            intervals.append(spans)
        earliest = None
        for left, right in combinations(intervals, 2):
            x = y = 0
            while x < len(left) and y < len(right):
                s, e, a, ai, aj = left[x]
                t, f, d, di, dj = right[y]
                start = max(s, t)
                if earliest is not None and start >= earliest[0]:
                    break
                n = min(e, f) - start
                offset = hit(a, d, start - s, start - t, n) if n > 0 else None
                if offset is not None:
                    if conflicts is not None and a[1] == 'M' and (d[1] == 'M'):
                        conflicts.setdefault((a, d), None)
                    if earliest is None or start + offset < earliest[0]:
                        choices = [((r, i), (u, j)) for r, i, u, j in [(a[0], aj, d[0], di), (d[0], dj, a[0], ai)] if i < len(cmds[r]) and j >= 0]
                        earliest = (start + offset, choices)
                    break
                x += int(e <= f)
                y += int(f <= e)
        return earliest[1] if earliest is not None else None
    best = None
    for serial in (robots, robots[::-1]):
        plan = schedule({((r, len(cmds[r]) - 1), (u, 0), cmds[r][-1].duration) for r, u in pairwise(serial)})
        if conflict(plan) is None:
            best = plan
            break
    if best: stats['serial_ticks']=best[0]; stats['reverse_serial']=int(serial!=robots)
    root = schedule([])
    beam = [(frozenset(), conflict(root))]
    if beam[0][1] is None:
        return root
    visited = set()
    while beam:
        pool = []
        for edges, choices in beam:
            stats['expanded'] += 1
            for source, target in choices:
                first = cmds[source[0]][source[1]]
                second = cmds[target[0]][target[1]]
                prior = next((e for e in edges if e[:2] == (source, target)), None)
                old_tick = prior[2] if prior else 0
                ticks = [first.duration]
                if vcp is not None:
                    ticks = vcp.offsets(first, second, old_tick, hit) + ticks
                for tick in ticks:
                    if tick <= old_tick:
                        continue
                    stats['generated'] += 1
                    if tick < first.duration:
                        stats['passage'] += 1
                    child = edges - {prior} | {(source, target, tick)}
                    variants = [child]
                    if vcp is not None and tick < first.duration and (not old_tick):
                        for extra in vcp.aligned(source, target, tick, cmds, hit):
                            if not any((e[:2] == extra[:2] for e in child)):
                                variants.append(child | {extra})
                                stats['aligned'] += 1
                                stats['generated'] += 1
                    for branch in variants:
                        if branch in visited or branch == edges:
                            stats['duplicate'] += 1
                            continue
                        visited.add(branch)
                        plan = schedule(branch)
                        if plan is None:
                            stats['cycle'] += 1
                        elif best and plan[0] >= best[0]:
                            stats['bound'] += 1
                        else:
                            more = conflict(plan)
                            if more is None:
                                best = plan
                                if vcp is not None:
                                    vcp.releases = {(u, j, r, i): delta for (u, j), (r, i), delta in branch if delta < cmds[u][j].duration}
                            else:
                                pool.append((plan[0], branch, more))
        pool = [item for item in pool if not best or item[0] < best[0]]
        stats['beam_cut'] += max(0, len(pool) - width)
        beam = [(e, c) for _, e, c in sorted(pool, key=lambda x: x[0])[:width]]
    return best

def shortcuts(p, r):
    for count in range(1, len(p) - 1):
        for removed in combinations(range(1, len(p) - 1), count):
            path = tuple((q for i, q in enumerate(p) if i not in removed))
            rad = tuple((x for i, x in enumerate(r, 1) if i not in removed))
            for blend in dict.fromkeys([rad] + [(v,) * len(rad) for v in (5, 15, 30)]):
                yield (removed, path, blend)

order=SimpleNamespace(Command=Command)
N = np.array(DIRECTIONS)
I,J = np.array(list(combinations(range(13),2))).T
V = np.cross(N[I],N[J])
B = np.linalg.pinv(np.stack((N[I],N[J]),axis=1))
F = V @ N.T

def edges(bounds):
    out=[]
    for i in (0,1):
        for j in (0,1):
            p = bounds[:,I,i,None]*B[:,:,0]+bounds[:,J,j,None]*B[:,:,1]
            u = p @ N.T
            lo,hi = bounds[:,None,:,0]-u,bounds[:,None,:,1]-u
            zero = abs(F)<1e-9
            d = np.where(zero,1,F)
            t0 = np.where(zero,-np.inf,np.where(F>0,lo,hi)/d).max(2)
            t1 = np.where(zero,np.inf,np.where(F>0,hi,lo)/d).min(2)
            valid = (t1>t0+1e-7) & ~np.any(zero & ((lo>1e-8)|(hi< -1e-8)),2)
            out.append(np.stack(((p+t0[:,:,None]*V)[valid],(p+t1[:,:,None]*V)[valid]),1))
    return np.concatenate(out)

