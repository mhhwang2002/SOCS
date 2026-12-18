"""Atomic DEVSph model of synchronized point-to-point joint motion."""

from math import inf, isfinite

from socs.devs import DEVSph
from socs.devs.TESBase import PortValue

from .joint_profile import brake_axis
from .motion_planner import MotionPlanner
from .trajectory import JointTrajectory


class JointRobot(DEVSph):
    """One robot with positions in radians and speed limits in radians/second.

    Send (command_id, JointTrajectory) on ?trajectory for direct playback.
    Send (command_id, target_angles) on ?move or (command_id, waypoints)
    on ?path. Waypoints are (seconds from start, joint angles) pairs.
    An optional third command field specifies a radius in joint-space radians
    for all interior points or a sequence with one radius per interior point.
    Zero stops at the point. Positive radii blend corners, reporting the arc
    midpoint on !waypoint. Omission preserves the original interpolation.
    The !done and !stopped ports return (command_id, joint_angles).
    An idle stop reports a None ID.

    Send (unique_run_id, candidate.waypoints[robot]) on ?route. Couple
    !motion_completed to the peer's ?motion_completed. Both carry
    (run_id, MotionCompleted). Load both routes before advancing the clock.
    With controller_index, report the initial pose and each stopped arrival
    to the controller. Only a matching (run_id, point) on ?grant can depart.
    """

    def __init__(self, name, initial_angles, speed_limits, parent=None, *,
                 acceleration_limits=None, report_waypoints=False, controller_index=None):
        self.controller_index = controller_index
        initial_angles = tuple(initial_angles)
        self.speed_limits = tuple(speed_limits)
        if not initial_angles or len(initial_angles) != len(self.speed_limits):
            raise ValueError("Provide one speed limit per joint.")
        if not all(isfinite(angle) for angle in initial_angles):
            raise ValueError("Initial joint angles must be finite.")
        if not all(isfinite(speed) and speed > 0 for speed in self.speed_limits):
            raise ValueError("Joint speed limits must be finite and positive.")
        self.acceleration_limits = (
            (4.0,) * len(initial_angles) if acceleration_limits is None else tuple(acceleration_limits)
        )
        if len(self.acceleration_limits) != len(initial_angles) or not all(
            isfinite(limit) and limit > 0 for limit in self.acceleration_limits
        ):
            raise ValueError("Provide one finite positive acceleration limit per joint.")
        super().__init__(name, parent, variables={"angles": initial_angles, "command_id": None,
                                                    "route": (), "received": set(), "emit_at": inf})
        self.add_input_ports("?trajectory", "?move", "?path", "?stop", "?reset")
        self.add_output_ports("!done", "!stopped")
        self.add_input_ports("?route", "?motion_completed")
        self.add_output_ports("!motion_completed")
        waypoint_output = None
        if report_waypoints:
            self.add_output_ports("!waypoint")
            waypoint_output = self._waypoint
        self.add_phase("Idle", tau=inf, initial=True)
        self.add_phase("Moving", tau=self._time_to_boundary)
        self.add_phase("Braking", tau=self._time_to_boundary)
        self.add_phase("ReportStop", tau=0)
        self.add_phase("Stopped", tau=inf)
        self._route_transitions()
        self.add_external_transition(
            "Idle", "Moving", input_port="?trajectory", action=self._start_trajectory, reschedule=True,
        )
        self.add_external_transition(
            "Idle", "Moving", input_port="?move", action=self._start, reschedule=True,
        )
        self.add_external_transition(
            "Idle", "Moving", input_port="?path", action=self._start_path, reschedule=True,
        )
        self.add_external_transition(
            "Moving", "Braking", input_port="?stop", action=self._start_braking, reschedule=True,
        )
        self.add_external_transition(
            "Idle", "ReportStop", input_port="?stop", reschedule=True,
        )
        self.add_external_transition(
            "Stopped", "Idle", input_port="?reset", reschedule=True,
        )
        self.add_internal_transition(
            "Moving", "Moving", guard=self._before_end, action=self._advance_axes, output=self._via_signal,
        )
        self.add_internal_transition(
            "Moving", "Moving", guard=self._at_waypoint, action=self._advance, output=waypoint_output,
        )
        self.add_internal_transition(
            "Moving", "Idle", guard=lambda m, e: not m._variable.route and self._is_final(m, e),
            action=self._finish,
            output=lambda model: PortValue("!done", (model._variable.command_id, model._variable.target)),
        )
        self.add_internal_transition(
            "ReportStop", "Stopped", action=self._clear_command,
            output=lambda model: PortValue("!stopped", (model._variable.command_id, model._variable.angles)),
        )
        self.add_internal_transition(
            "Braking", "Braking", guard=self._before_end, action=self._advance_axes,
        )
        self.add_internal_transition(
            "Braking", "Stopped", guard=self._at_end, action=self._finish,
            output=lambda model: PortValue("!stopped", (model._variable.command_id, model._variable.target)),
        )

    def _route_transitions(self):
        self.add_phase("Arrived", tau=0)
        self.add_phase("Dispatch", tau=0)
        self.add_phase("WaitSignal", tau=inf)
        self.add_external_transition("Idle", "Arrived", input_port="?route",
                                     action=self._load_route, reschedule=True)
        if self.controller_index is not None:
            self.add_input_ports("?grant")
            # The zero-time grant can arrive before Dispatch enters WaitSignal.
            for phase in ("Dispatch", "WaitSignal"):
                self.add_external_transition(
                    phase, "Dispatch", input_port="?grant", reschedule=True,
                    guard=lambda m, e: e.value == (m._variable.command_id, m._variable.point),
                    action=self._remember)
        else:
            self._peer_transitions()
        for phase in ("Arrived", "Dispatch", "WaitSignal"):
            self.add_external_transition(phase, "ReportStop", input_port="?stop", reschedule=True)
        self.add_internal_transition(
            "Moving", "Arrived", guard=lambda m, e: bool(m._variable.route) and m._is_final(m, e),
            action=self._arrive)
        # Publish arrival before requesting permission to leave the same point.
        self.add_internal_transition("Arrived", "Dispatch", output=self._completion)
        self.add_internal_transition(
            "Dispatch", "WaitSignal", guard=lambda m, e: m._blocked())
        self.add_internal_transition(
            "Dispatch", "Moving", guard=lambda m, e: not m._blocked() and not m._last_point(),
            action=self._depart)
        self.add_internal_transition(
            "Dispatch", "Idle", guard=lambda m, e: not m._blocked() and m._last_point(),
            output=lambda m: PortValue("!done", (m._variable.command_id, m._variable.angles)),
            action=self._clear_command)

    def _peer_transitions(self):
        for phase in ("Moving", "Arrived", "Dispatch", "WaitSignal"):
            self.add_external_transition(
                phase, phase, input_port="?motion_completed", reschedule=False,
                guard=lambda m, e: m._accepts(e) and not m._wakes(e), action=self._remember)
        self.add_external_transition(
            "WaitSignal", "Dispatch", input_port="?motion_completed", reschedule=True,
            guard=lambda m, e: m._wakes(e), action=self._remember)

    def _load_route(self, model, event):
        run, points = event.value
        route = tuple(points)
        v = self._variable
        if not route or route[0].pose != v.angles:
            raise ValueError("Route must start at the robot's current pose.")
        if route[0].rounding or route[-1].rounding or any(p.wait and p.rounding for p in route):
            raise ValueError("Endpoints and waits must have zero rounding.")
        planner = MotionPlanner(self.speed_limits, self.acceleration_limits)
        blocks = {}
        start = 0
        timed = [(0., route[0].pose)]
        for i, point in enumerate(route[1:], 1):
            # Seed the blended profile with acceleration-aware leg durations.
            # Speed-only estimates make short legs stretch the entire block.
            duration = planner.move(route[i-1].pose, point.pose).duration
            if not duration:
                raise ValueError("Consecutive route points must differ.")
            timed.append((timed[-1][0]+duration, point.pose))
            if not point.rounding:
                blocks[start] = planner.path(timed, rounding=[p.rounding for p in route[start+1:i]])
                timed = [(0., point.pose)]
                start = i
        v.command_id, v.route, v.blocks = run, route, blocks
        v.point = 0
        v.received = set()

    def _accepts(self, event):
        run, signal = event.value
        v = self._variable
        return run == v.command_id and signal is not None and any(p.wait_for == signal for p in v.route)

    def _wakes(self, event):
        return (self.phase == "WaitSignal" and self._accepts(event)
                and event.value[1] == self._variable.route[self._variable.point].wait_for)

    @staticmethod
    def _remember(model, event):
        model._variable.received.add(event.value[1])

    def _last_point(self):
        return self._variable.point == len(self._variable.route)-1

    def _blocked(self):
        v = self._variable
        if self.controller_index is not None:
            return not self._last_point() and v.point not in v.received
        point = v.route[v.point]
        return point.wait and point.wait_for not in v.received

    def _depart(self, model, event):
        v = self._variable
        self._begin(v.command_id, v.blocks[v.point])

    @staticmethod
    def _arrive(model, event):
        v = model._variable
        v.angles = v.target
        v.point += 1

    @staticmethod
    def _completion(model):
        v = model._variable
        signal = v.route[v.point].emit
        if model.controller_index is not None:
            from socs.planning import MotionCompleted
            signal = MotionCompleted(model.controller_index, v.point)
        if signal is not None:
            return PortValue("!motion_completed", (v.command_id, signal))

    def _via_signal(self, model):
        if self.tNow >= self._variable.emit_at:
            return self._completion(model)

    def _start(self, model, event):
        command_id, target = event.value
        planner = MotionPlanner(self.speed_limits, self.acceleration_limits)
        self._begin(command_id, planner.move(model._variable.angles, target))

    def _start_path(self, model, event):
        command_id, waypoints, *options = event.value
        if len(options) > 1:
            raise ValueError("Expected at most one radius specification.")
        planner = MotionPlanner(self.speed_limits, self.acceleration_limits)
        self._begin(command_id, planner.path(waypoints, *options))

    def _start_trajectory(self, model, event):
        self._begin(*event.value)

    def _begin(self, command_id, trajectory):
        state = self._variable
        if not isinstance(trajectory, JointTrajectory):
            raise TypeError("Expected a JointTrajectory.")
        if trajectory.start != state.angles:
            raise ValueError("The path must start at the current joint angles.")
        for planned, allowed in ((trajectory.speed_limits, self.speed_limits),
                                 (trajectory.acceleration_limits, self.acceleration_limits)):
            if len(planned) != len(allowed) or any(a > b for a, b in zip(planned, allowed)):
                raise ValueError("Trajectory was planned with higher joint limits.")
        state.command_id = command_id
        state.trajectory = trajectory
        state.times = trajectory.times
        state.path_start = self.tNow
        state.segment = 0
        self._schedule_segment()

    def _schedule_segment(self):
        state = self._variable
        state.target = state.trajectory.target(state.segment)
        state.started_at = self.tNow
        state.ends_at = state.path_start + state.times[state.segment + 1]
        phases = state.trajectory.phases(state.segment)
        state.axis_phases = tuple(axis[0][1] for axis in phases)
        state.boundaries = tuple(
            tuple((state.started_at + offset, phase) for offset, phase in axis[1:]
                  if state.started_at + offset < state.ends_at)
            for axis in phases
        )

    @staticmethod
    def _time_to_boundary(model):
        state = model._variable
        next_time = min((axis[0][0] for axis in state.boundaries if axis),
                        default=state.ends_at)
        return min(next_time, state.emit_at) - model.tNow

    @staticmethod
    def _before_end(model, event):
        return model.tNow < model._variable.ends_at

    @staticmethod
    def _at_end(model, event):
        return model.tNow >= model._variable.ends_at

    def _at_waypoint(self, model, event):
        state = model._variable
        return self._at_end(model, event) and state.segment + 2 < len(state.times)

    def _is_final(self, model, event):
        return self._at_end(model, event) and not self._at_waypoint(model, event)

    @staticmethod
    def _advance_axes(model, event):
        state = model._variable
        if model.tNow >= state.emit_at:
            state.emit_at = inf
        phases, pending = [], []
        for phase, boundaries in zip(state.axis_phases, state.boundaries):
            while boundaries and boundaries[0][0] <= model.tNow:
                (_, phase), *remaining = boundaries
                boundaries = tuple(remaining)
            phases.append(phase)
            pending.append(boundaries)
        state.axis_phases = tuple(phases)
        state.boundaries = tuple(pending)

    def _advance(self, model, event):
        state = model._variable
        state.angles = state.target
        state.segment += 1
        self._schedule_segment()
        if state.route:
            state.point += 1
            if state.route[state.point].emit is not None:
                state.emit_at = self.tNow + state.trajectory.arc_exit_offset(state.segment)

    @staticmethod
    def _waypoint(model):
        state = model._variable
        return PortValue("!waypoint", (state.command_id, state.segment + 1, state.target))

    def joint_angles(self, time):
        """Evaluate the commanded joint position at the given simulation time."""
        return self.joint_state(time)[0]

    def joint_phases(self):
        """Return the speed phase currently active on each axis."""
        state = self._variable
        if self.phase in {"Moving", "Braking"}:
            return state.axis_phases
        return ("Holding",) * len(state.angles)

    def joint_state(self, time):
        """Return the joint position and velocity vectors at simulation time."""
        state = self._variable
        if self.phase not in {"Moving", "Braking"}:
            return state.angles, (0,) * len(state.angles)
        elapsed = max(0, min(time, state.ends_at) - state.started_at)
        if self.phase == "Braking":
            return tuple(zip(*self._braking_samples(elapsed)))
        offset = min(state.times[state.segment] + elapsed, state.times[state.segment + 1])
        return state.trajectory.at(offset)

    def _braking_samples(self, elapsed):
        state = self._variable
        return tuple(brake_axis(angle, speed, limit, elapsed) for angle, speed, limit in zip(
            state.angles, state.brake_speeds, self.acceleration_limits
        ))

    def _start_braking(self, model, event):
        angles, velocities = model.joint_state(model.tNow)
        state = model._variable
        state.angles = angles
        state.emit_at = inf
        state.brake_speeds = velocities
        state.started_at = model.tNow
        durations = tuple(abs(v) / a for v, a in zip(velocities, self.acceleration_limits))
        duration = max(durations)
        state.ends_at = state.started_at + duration
        state.axis_phases = tuple("Decelerating" if seconds else "Holding" for seconds in durations)
        state.boundaries = tuple(
            ((state.started_at + seconds, "Holding"),) if 0 < seconds < duration else ()
            for seconds in durations
        )
        state.target = tuple(position for position, _ in model._braking_samples(duration))

    def _finish(self, model, event):
        model._variable.angles = model._variable.target
        self._clear_command(model, event)

    @staticmethod
    def _clear_command(model, event):
        v = model._variable
        v.command_id = None
        v.route, v.blocks, v.received, v.emit_at = (), {}, set(), inf
