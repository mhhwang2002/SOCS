"""Offline CUDA SVH coordination of ABB weld cycles and transfers."""

import json
from dataclasses import replace
from itertools import combinations, pairwise, permutations, product
from math import degrees
from pathlib import Path

import cupy as cp
import numpy as np

from socs.spatial.cuda_swept_bvh import CudaSweptBVH
from socs.spatial.polyhedral_sweep import parts_may_intersect
from .ClearWeldPlan import repair_transfers
from .MultiRobotPathPlanner import avoid_parked, occupancy
from .WeldPointPlanner import EDGES, FRAME_INTERVAL, WeldPointPlanner, motion_cost, shortest_postures
from .WeldSweptGeometry import WeldPolyhedralSweeper
from .WeldTraffic import command_paths, add_waiting_pose
from .weld_svh_devs import execute, check_meshes


class WeldSVH:
    def __init__(self, arms):
        self.engine = CudaSweptBVH()
        self.sweepers = {a.edge.name: WeldPolyhedralSweeper(a) for a in arms}
        self.queries = 0

    def tree(self, name, targets):
        sweeper = self.sweepers[name]
        if len(targets) == 1:
            targets = targets*2
        parts = [sweeper.segment(q, r, c, d)
                 for (q,c),(r,d) in pairwise(targets)]
        flat = [part for segment in parts for part in segment]
        bounds = np.asarray([p.intervals for p in flat]).reshape(len(parts), -1, 13, 2)
        return (bounds[:,:,:3,0].min((0,1)), bounds[:,:,:3,1].max((0,1)),
                self.engine.build(cp.asarray(bounds)), flat, bounds.reshape(-1,13,2))

    def hit(self, a, b):
        if (a[0] > b[1]).any() or (b[0] > a[1]).any():
            return False
        self.queries += 1
        if not self.engine.query(a[2], b[2]).intersects:
            return False
        # Refine 26-DOP hits with padded separating planes of the swept OBBs.
        x, y = a[4], b[4]
        for k in range(0, len(x), 96):
            u = x[k:k+96]
            possible = (u[:,None,0,0] <= y[:,0,1]) & (y[:,0,0] <= u[:,None,0,1])
            i,j = np.nonzero(possible)
            for d in range(1,13):
                keep = (u[i,d,0] <= y[j,d,1]) & (y[j,d,0] <= u[i,d,1])
                i,j = i[keep],j[keep]
                if not len(i):
                    break
            if any(parts_may_intersect(a[3][k+m], b[3][n]) for m,n in zip(i,j)):
                return True
        return False


def sweep_table(svh, paths):
    """Even indices are parked poses. Odd indices are motion sweeps."""
    trees = {}
    for name, cmds in paths.items():
        for i, cmd in enumerate(cmds):
            trees[name, 2*i] = svh.tree(name, cmd.targets[:1])
            trees[name, 2*i+1] = svh.tree(name, cmd.targets)
        trees[name, 2*len(cmds)] = svh.tree(name, cmds[-1].targets[-1:])
    blocked = set()
    for a, b in combinations(paths, 2):
        for i in range(2*len(paths[a])+1):
            for j in range(2*len(paths[b])+1):
                if (i%2 or j%2) and svh.hit(trees[a,i], trees[b,j]):
                    blocked.add((a,i,b,j))
        print(a,b,len(blocked),flush=True)
    return blocked


def select_postures(arm):
    """A* over IK layers on a fixed reference traversal, before choosing order."""
    fixture = WeldPolyhedralSweeper(arm)
    layers = [tuple(p for p in layer if fixture.fixture_clear(p.joints, p.joints))
              for layer in arm.layers]
    first, last = arm.homes
    cost, chain = shortest_postures(((first,), *layers, (last,)), arm.link)
    selected = tuple(p for _, p in chain[:-1])
    for p in selected:
        if not arm.close_motion(p, check_weld=True):
            raise ValueError("Invalid weld")
    return selected, dict(reference_rad=cost, counts=list(map(len, layers)),
                          twists_deg=[round(degrees(p.twist)) for p in selected],
                          q_open_rad=[p.joints for p in selected], points_xz_m=arm.edge.welds)


def select_order(arm, selected):
    """Exhaust the 8! visit orders using actual nominal transfer joint travel."""
    start, end = arm.homes
    points = (start, *selected, end)
    costs = {}
    for i in range(len(points)-1):
        for j in range(1, len(points)):
            if i == j or (not i and j == len(points)-1):
                continue
            path = arm.link(points[i], points[j])
            costs[i,j] = motion_cost(path) if path else float("inf")
    def score(order):
        return round(sum(costs[a,b] for a,b in pairwise((0,*order,len(points)-1))), 9)
    choices = permutations(range(1,len(points)-1))
    cost, order = min((score(order), order) for order in choices)
    return tuple(j-1 for j in order), dict(reference_order=order, nominal_rad=cost)


def prepare():
    arms = {e.name: WeldPointPlanner(e) for e in EDGES}
    choices = {r: select_postures(a) for r,a in arms.items()}
    orders = {r: select_order(a, choices[r][0]) for r,a in arms.items()}
    paths, geometry, report = {}, {}, {}
    for r, arm in arms.items():
        order, data = orders[r]
        selected, detail = choices[r]
        postures = [selected[i] for i in order]
        moves, repairs = repair_transfers(arm, postures)
        paths[r] = command_paths(arm, order, postures, moves)
        geometry[r] = arm, moves
        report[r] = dict(**data, **detail, repaired_legs=repairs)
        print(r, data, detail['twists_deg'],flush=True)
    return arms, paths, geometry, report


def coordinate(paths, blocked, reverse, priority, dead):
    """Search the untimed product of completed command counts. No time discretization."""
    names = tuple(paths)
    sizes = {r:len(paths[r]) for r in names}
    conflicts = {r:[{} for _ in paths[r]] for r in names}
    for a,i,b,j in sorted(blocked):
        if a not in paths or b not in paths:
            continue
        if a in reverse:
            i = 2*sizes[a]-i
        if b in reverse:
            j = 2*sizes[b]-j
        for r,u,s,v in ((a,i,b,j),(b,j,a,i)):
            if u%2:
                conflicts[r][u//2].setdefault(s,set()).add(v)
    ranks = {r:i for i,r in enumerate(priority)}
    # A joint state can only reach the goal if all its pair projections can.
    unreachable = {}
    for a,b in combinations(names,2):
        bad = set()
        for x in range(sizes[a],-1,-1):
            for y in range(sizes[b],-1,-1):
                if x == sizes[a] and y == sizes[b]:
                    continue
                can_a = (x < sizes[a] and 2*y not in conflicts[a][x].get(b, ())
                         and (x+1,y) not in bad)
                can_b = (y < sizes[b] and 2*x not in conflicts[b][y].get(a, ())
                         and (x,y+1) not in bad)
                if not (can_a or can_b):
                    bad.add((x,y))
        unreachable[a,b] = bad
    def search(pos, done, trace):
        key = tuple(pos.values())
        if key in dead or any((pos[a],pos[b]) in bad for (a,b),bad in unreachable.items()):
            return None
        options = []
        for r,i in pos.items():
            if i == sizes[r]:
                continue
            deps = []
            for s, obstacles in conflicts[r][i].items():
                if 2*pos[s] in obstacles:
                    break
                # Earlier conflicting motion must finish before we can leave.
                j = max((v//2 for v in obstacles if v%2 and v < 2*pos[s]),default=-1)
                if j >= 0:
                    deps.append((s,j))
            else:
                t = max([done.get((r,i-1),0)] + [done[d] for d in deps])
                duration = paths[r][-1-i if r in reverse else i].duration
                options.append((t,ranks[r],r,i,t+duration,deps))
        if all(pos[r]==sizes[r] for r in names):
            return trace
        for start,_,r,i,end,deps in sorted(options):
            result = search({**pos,r:i+1},{**done,(r,i):end},trace+[(r,i,start,end,deps)])
            if result is not None:
                return result
        dead.add(key)
        return None
    return search(dict.fromkeys(names,0),{},[])


def best_plan(paths, blocked):
    results = []
    names = tuple(paths)
    for flags in product((False,True),repeat=len(names)):
        reverse = {r for r,f in zip(names,flags) if f}
        dead = set()
        for priority in permutations(names):
            trace = coordinate(paths,blocked,reverse,priority,dead)
            if trace is None:
                break
            if trace:
                ends = {r:t for r,_,_,t,_ in trace}
                results.append((max(ends.values()),sum(ends.values()),sorted(reverse),priority,trace))
    if not results:
        raise RuntimeError("No feasible command interleaving")
    return min(results),len(results)

def repair(arms, paths, robot, index, parked):
    obstacles = [occupancy(arms[s], *paths[s][j].targets[0]) for s,j in parked.items()]
    route = list(paths[robot])
    detour = avoid_parked(arms[robot], route[index], obstacles)
    if detour is None:
        raise RuntimeError(f"No detour for {robot} leg {index}")
    route[index] = detour
    paths[robot] = tuple(route)


def make_cases():
    arms, paths, geometry, report = prepare()
    # Reference poses for RRT proposals only. SVH checks every resulting
    # transfer against every other arm before any ordering is accepted.
    add_waiting_pose(paths, geometry)
    repair(arms, paths, 'D', -1, dict(A=0,B=0,C=0))
    pair = {r:paths[r] for r in 'AD'}
    repair(arms, paths, 'A', 0, dict(B=9,D=3,C=0))
    repair(arms, paths, 'A', -1, dict(B=0,D=0,C=-1))
    return arms, report, {"AD":pair, "ABCD":split_transfers(paths)}


def split_transfers(paths, ticks=20):
    """Permit earlier release on long open-gun moves. Never split weld cycles."""
    result = {}
    for r,commands in paths.items():
        parts = []
        for cmd in commands:
            stride = ticks if cmd.duration > 100 and not cmd.label.startswith(("weld ", "move to waiting pose")) else cmd.duration
            for k in range(0,cmd.duration,stride):
                end = min(k+stride,cmd.duration)+1
                parts.append(replace(cmd,index=len(parts),targets=cmd.targets[k:end],frames=cmd.frames[k:end]))
        result[r] = tuple(parts)
    return result


def orient(paths, reverse):
    result = {}
    for r, commands in paths.items():
        if r not in reverse:
            result[r] = commands
            continue
        ordered = []
        next_label = "return home"
        labels = []
        for c in commands:
            if c.label.startswith("weld"):
                labels.append(c.label)
                next_label = "transfer to "+c.label.split()[-1]
            elif c.label == "move to waiting pose":
                labels.append(next_label)
                next_label = "move to waiting pose"
            else:
                labels.append(next_label)
        for i,c in enumerate(reversed(commands)):
            label = labels[-1-i]
            ordered.append(replace(c, label=label,index=i,targets=c.targets[::-1],frames=c.frames[::-1]))
        result[r] = tuple(ordered)
    return result


def finish(arms, report, paths, best, count, queries):
    makespan, _, reverse, priority, trace = best
    paths = orient(paths, reverse)
    board = execute(paths,trace)
    print('DEVS complete', makespan*FRAME_INTERVAL, flush=True)
    tracks = {r:[cs[0].targets[0]] for r,cs in paths.items()}
    schedule = []
    for r,i,t,end,deps in sorted(trace,key=lambda x:(x[2],x[0])):
        c = paths[r][i]
        track = tracks[r]
        if track[-1] != c.targets[0] or len(track)>t+1:
            raise RuntimeError("Disconnected path")
        wait = t+1-len(track)
        track.extend([track[-1]]*wait)
        track.extend(c.targets[1:])
        schedule.append(dict(robot=r,command=i+1,label=c.label,start_tick=t,end_tick=end,
                             wait_ticks=wait,requires=[[s,j+1] for s,j in deps]))
    results = {}
    for r,cs in paths.items():
        order = [int(c.label.split()[-1]) for c in cs if c.label.startswith('weld')]
        if sorted(order)!=list(range(1,9)):
            raise RuntimeError("Incomplete weld coverage")
        fixture = WeldPolyhedralSweeper(arms[r])
        for c in cs:
            for (a,x),(b,y) in pairwise(c.targets):
                if not fixture.fixture_clear(a,b,x,y,welding=c.label.startswith("weld")):
                    raise RuntimeError(f"Fixture interference in {r} {c.label}")
        results[r] = dict(report[r],order=order,
                          wait_s=round(sum(j['wait_ticks'] for j in schedule if j['robot']==r)*FRAME_INTERVAL,4),
                          home_s=round((len(tracks[r])-1)*FRAME_INTERVAL,4),
                          travel_rad=motion_cost([q for q,_ in tracks[r]]))
    samples = check_meshes({r:arms[r] for r in paths},tracks)
    return dict(robots=results, tick_s=FRAME_INTERVAL, makespan_s=makespan*FRAME_INTERVAL,
                priority=priority, feasible_trials=count, cuda_svh_queries=queries,
                mesh_samples=samples, completed_commands=len(board.job_state), schedule=schedule,
                tracks_q_rad_closure=tracks)


def save_case(name, data):
    file = Path(__file__).with_name(f'weld_svh_{name}.json')
    file.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf8')
    print(name, data['makespan_s'],data['mesh_samples'],flush=True)


def main():
    arms, report, cases = make_cases()
    for name, paths in cases.items():
        svh = WeldSVH(arms.values())
        blocked = sweep_table(svh,paths)
        best, count = best_plan(paths,blocked)
        save_case(name,finish(arms,report,paths,best,count,svh.queries))


if __name__ == '__main__':
    main()


