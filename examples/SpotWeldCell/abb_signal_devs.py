"""Run two ABB arms with central DEVS traffic control or direct completion signals.

python -m examples.SpotWeldCell.abb_signal_devs
"""

from dataclasses import asdict
from json import dumps
from math import isfinite
from pathlib import Path

from socs.devs import CoupledDEVS
from socs.devs.TESBase import PortValue
from socs.robots.serial_arm import JointRobot
from socs.robots.serial_arm.abb_irb120 import SPEED_LIMITS, SIM_ACCELERATION_LIMITS, JOINT_LIMITS


def simulate(routes, run, probe=None, *, controlled=True, zones=None):
    cell = CoupledDEVS("cell")
    robots = [JointRobot(name, route[0].pose, SPEED_LIMITS,
                         acceleration_limits=SIM_ACCELERATION_LIMITS,
                         controller_index=i if controlled else None)
              for i, (name, route) in enumerate(zip("AB", routes, strict=True))]
    cell.add_components(*robots)
    for i, arm in enumerate(robots):
        cell.add_output_ports(f"!done{i}", f"!signal{i}")
        cell.add_couple((arm, "!done"), (cell, f"!done{i}"))
        cell.add_couple((arm, "!motion_completed"), (cell, f"!signal{i}"))
        if not controlled:
            cell.add_input_ports(f"?route{i}")
            cell.add_couple((cell, f"?route{i}"), (arm, "?route"))
            cell.add_couple((arm, "!motion_completed"), (robots[1-i], "?motion_completed"))
    if controlled:
        from socs.robots.serial_arm.traffic_controller import MultiRobotDEVSController
        controller = MultiRobotDEVSController(routes, run, zones=zones)
        cell.add_components(controller)
        controller.connect(cell, robots)
    cell.set_init_total_state(0.)
    if not controlled:
        for i, route in enumerate(routes):
            cell.Delta_x(PortValue(f"?route{i}", (run, route)), 0.)

    events, samples = [], []
    wait = [0., 0.]
    done = [None, None]
    tick = 0
    def sample(t):
        samples.append(tuple(q for arm in robots for q in arm.joint_angles(t)))

    while isfinite(cell.tNext):
        t = cell.tNext
        phases = [arm.phase for arm in robots]
        for i, phase in enumerate(phases):
            if phase == "WaitSignal":
                wait[i] += t-cell.tNow
        if probe is not None:
            while tick/1000 < t:
                sample(tick/1000)
                tick += 1
            sample(t)
        for output in cell.Delta_y(t):
            i = int(output.port[-1])
            if output.port.startswith("!signal"):
                if controlled:
                    continue
                signal = output.value[1]
                events.append(dict(t=t, event="completed", signal=asdict(signal),
                                   receiver_phase=phases[1-i]))
            else:
                done[i] = t
                events.append(dict(t=t, event="done", robot=i))
        for i, arm in enumerate(robots):
            if not controlled and phases[i] == "Arrived" and arm.phase == "Dispatch":
                point = arm._variable.point
                if routes[i][point].wait:
                    events.append(dict(t=t, robot=i, waypoint=point, event="check",
                                       received=not arm._blocked()))
            if phases[i] != arm.phase and "WaitSignal" in (phases[i], arm.phase):
                events.append(dict(t=t, robot=i, event="wait" if arm.phase == "WaitSignal" else "resume"))
    if None in done or any(arm.phase != "Idle" for arm in robots):
        raise RuntimeError(f"Blocked execution {run}: {[arm.phase for arm in robots]}")
    for arm, route in zip(robots, routes):
        if arm.joint_angles(cell.tNow) != route[-1].pose:
            raise RuntimeError(f"Wrong final pose in {run}")
    if probe is not None:
        for offset in range(0, len(samples), 1024):
            if any(probe.check_joint_batch(samples[offset:offset+1024])):
                raise RuntimeError(f"Mesh collision in {run}")
    if controlled:
        board = controller.roadmap
        if len(board.finished) != len(robots) or board.pending or board.active:
            raise RuntimeError("Unfinished controller state")
        events = [dict(t=t, event=kind, robot=i, waypoint=j)
                  for t, kind, i, j in board.history]
    return dict(run=run, makespan_s=max(done), done_s=done, wait_s=wait,
                checked_poses=len(samples), events=events,
                jobs=list(board.job_state.values()) if controlled else [])


def main():
    from socs.collision_probe import CudaCollisionProbe
    from socs.planning import UntimedMultiRobotPlanner
    from .untimed_abb_layouts import LAYOUTS, make_layout

    rows = []
    for layout in LAYOUTS:
        scene, model, start, goal, _ = make_layout(layout)
        planner = UntimedMultiRobotPlanner.from_scene(
            scene, kinematics=model, limits=JOINT_LIMITS*2, batch_size=4,
            edge_resolution=.003125, sweep_resolution=.12)
        probe = CudaCollisionProbe(scene, kinematics=model)
        plan = planner.plan(start, goal)
        if not plan.candidates:
            raise RuntimeError(f"No plan for {layout.name}")
        for index, candidate in enumerate(plan.candidates):
            run = f"{layout.name}/{index}"
            result = simulate(candidate.waypoints, run, probe)
            baseline = simulate(candidate.waypoints, run, controlled=False)
            if any(result[k] != baseline[k] for k in ("done_s", "wait_s")):
                raise RuntimeError(f"Unexpected controller timing difference for {run}")
            result.update(direct_makespan_s=baseline["makespan_s"], strategy=candidate.strategy, first_robot=candidate.first_robot,
                          waiting_pose=candidate.waiting_pose)
            rows.append(result)
            print(run, candidate.strategy, result["makespan_s"], result["wait_s"], flush=True)
    Path(__file__).with_name("abb_controller_devs_results.json").write_text(
        dumps(rows, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
