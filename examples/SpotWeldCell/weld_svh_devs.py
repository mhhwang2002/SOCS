"""Execute SVH-ordered weld commands through the shared DEVS traffic controller."""

from itertools import combinations, product
from math import isfinite

import numpy as np

from socs.collision_probe import CudaCollisionProbe
from socs.devs import CoupledDEVS
from socs.devs.TESBase import PortValue
from socs.planning import MotionCompleted, UntimedWaypoint
from socs.robots.serial_arm.traffic_controller import MultiRobotDEVSController

from .WeldTraffic import TimedWeldRobot
from .door_weld import pose_boxes, transform, scaled


class WeldArm(TimedWeldRobot):
    """One controller block per full transfer or close/dwell/reopen operation."""
    def __init__(self, name, index, commands):
        super().__init__(name, commands[0].targets[0], stop_on_collision=True)
        self.controller_index = index
        self.commands = commands
        self.add_input_ports("?route", "?grant", "?stop")
        self.add_output_ports("!motion_completed")

    def tau(self):
        return 0 if self.phase == "Ready" else super().tau()

    def delta_x(self, event):
        v = self._variable
        if event.port == "?route":
            v.run, v.index = event.value[0], 0
            self.phase = "Ready"
            return True
        if event.port == "?grant":
            if event.value != (v.run, v.index):
                raise ValueError("Grant for wrong weld block")
            return super().delta_x(PortValue("?path", self.commands[v.index]))
        if event.port == "?stop":
            return super().delta_x(PortValue("?collided", "stop"))
        return super().delta_x(event)

    def delta_y(self):
        v = self._variable
        if self.phase == "Ready":
            self.phase = "Idle"
        else:
            super().delta_y()
            v.index += 1
        signal = MotionCompleted(self.controller_index, v.index)
        return PortValue("!motion_completed", (v.run, signal))


def execute(paths, trace):
    names = tuple(paths)
    routes = [tuple(UntimedWaypoint(c.targets[0][0]) for c in commands)
              + (UntimedWaypoint(commands[-1].targets[-1][0]),) for commands in paths.values()]
    deps = {(names.index(r), i): [MotionCompleted(names.index(s), j+1) for s,j in needs]
            for r,i,_,_,needs in trace}
    controller = MultiRobotDEVSController(routes, ''.join(names), prerequisites=deps)
    cell = CoupledDEVS("weld")
    robots = [WeldArm(r,i,paths[r]) for i,r in enumerate(names)]
    cell.add_components(controller,*robots)
    controller.connect(cell, robots)
    cell.set_init_total_state(0)
    while isfinite(cell.tNext):
        cell.Delta_y(cell.tNext)
    board = controller.roadmap
    if len(board.finished) != len(names) or board.active or board.pending:
        raise RuntimeError("Unfinished weld operations")
    for robot in robots:
        if robot.pose_at(cell.tNow) != robot.initial_pose:
            raise RuntimeError("Home mismatch")
    for r,i,t,end,_ in trace:
        job = board.job_state[controller.run,names.index(r),i]
        if (t,end) != (job['start_s'],job['done_s']):
            raise RuntimeError("DEVS and predicted schedule disagree")
    return board


def cuboid(half):
    vertices = np.asarray(list(product((-1,1), repeat=3)))*half
    triangles = []
    for axis in range(3):
        for sign in (-1,1):
            face = vertices[np.sign(vertices[:,axis]) == sign]
            triangles.extend(face[[[0,1,2],[2,1,3]]])
    return triangles


def check_meshes(arms, tracks):
    """Sample arm pairs and nonadjacent self pairs at 5 ms, including holds."""
    robots, excluded = [], []
    for r, arm in arms.items():
        links = []
        for j, (_,box) in enumerate(pose_boxes(arm.edge,*tracks[r][0],arm.joints,arm.links)):
            if j < len(arm.links):
                vertices, faces = arm.meshes[j]
                triangles = np.asarray(vertices)[np.asarray(faces)]*arm.edge.scale
            else:
                triangles = cuboid(box.half_sizes)
            links.append(dict(id=f"{r}.{j}",triangles=triangles))
        # Adjacent arm links share a joint. Treat the gun as a single assembly
        # attached to the flange, with intentional internal electrode contact.
        for i, j in combinations(range(len(links)), 2):
            if j == i+1 or i >= len(arm.links)-1:
                excluded.append((links[i]["id"], links[j]["id"]))
        robots.append(dict(links=links))
    probe = CudaCollisionProbe(dict(robots=robots,obstacles=[],excluded_pairs=excluded))
    def frames(step):
        transforms = {}
        for r, arm in arms.items():
            track = tracks[r]
            k = min(step//4,len(track)-1)
            a, x = track[k]
            b, y = track[min(k+1,len(track)-1)]
            u = step%4/4
            q = tuple(v+(w-v)*u for v,w in zip(a,b))
            for j, (_,box) in enumerate(pose_boxes(arm.edge,q,x+(y-x)*u,arm.joints,arm.links)):
                origin = box.center
                if j < len(arm.links):
                    origin = transform(origin,box.axes,scaled(arm.links[j][1],-1))
                transforms[f"{r}.{j}"] = dict(origin=origin,basis=box.axes)
        return transforms
    count = 4*(max(map(len,tracks.values()))-1)+1
    for offset in range(0,count,128):
        batch = [frames(i) for i in range(offset,min(count,offset+128))]
        for i,hits in enumerate(probe.check_transform_batch(batch)):
            if hits:
                raise RuntimeError(f"Mesh collision at {(offset+i)*.005}s: {hits[:3]}")
    return count

