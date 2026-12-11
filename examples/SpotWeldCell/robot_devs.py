"""Atomic DEVSph model of synchronized point-to-point joint motion."""

from math import inf, isfinite

from socs.devs import DEVSph
from socs.devs.TESBase import PortValue

from .joint_profile import brake_axis, plan_profiles


class JointRobot(DEVSph):
    """One robot with positions in radians and speed limits in radians/second.

    Send (command_id, target_angles) on ?move or (command_id, waypoints)
    on ?path. Waypoints are (seconds from start, joint angles) pairs.
    The !done and !stopped ports return (command_id, joint_angles).
    An idle stop reports a None ID.
    """

    def __init__(self, name, initial_angles, speed_limits, parent=None, *,
                 acceleration_limits=None, report_waypoints=False):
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
        super().__init__(name, parent, variables={"angles": initial_angles, "command_id": None})
        self.add_input_ports("?move", "?path", "?stop", "?reset")
        self.add_output_ports("!done", "!stopped")
        waypoint_output = None
        if report_waypoints:
            self.add_output_ports("!waypoint")
            waypoint_output = self._waypoint
        self.add_phase("Idle", tau=inf, initial=True)
        self.add_phase("Moving", tau=self._time_to_boundary)
        self.add_phase("Braking", tau=self._time_to_boundary)
        self.add_phase("ReportStop", tau=0)
        self.add_phase("Stopped", tau=inf)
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
            "Moving", "Moving", guard=self._before_end, action=self._advance_axes,
        )
        self.add_internal_transition(
            "Moving", "Moving", guard=self._at_waypoint, action=self._advance, output=waypoint_output,
        )
        self.add_internal_transition(
            "Moving", "Idle", guard=self._is_final, action=self._finish,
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

    def _start(self, model, event):
        command_id, target = event.value
        target = tuple(target)
        state = model._variable
        if len(target) != len(state.angles) or not all(isfinite(angle) for angle in target):
            raise ValueError("Provide a finite target angle for each joint.")
        duration = max(
            abs(end - start) / speed
            for start, end, speed in zip(state.angles, target, self.speed_limits)
        )
        if not isfinite(duration):
            raise ValueError("Joint move duration must be finite.")
        self._begin(command_id, ((0, state.angles), (duration, target)))

    def _start_path(self, model, event):
        command_id, waypoints = event.value
        points = tuple((time, tuple(angles)) for time, angles in waypoints)
        current = model._variable.angles
        if not points or points[0] != (0, current):
            raise ValueError("The path must start at time zero at the current joint angles.")
        for (start_time, start), (end_time, end) in zip(points, points[1:]):
            if not isfinite(end_time) or end_time <= start_time:
                raise ValueError("Path timestamps must be finite and strictly increasing.")
            if len(end) != len(current) or not all(isfinite(angle) for angle in end):
                raise ValueError("Provide a finite target angle for each joint.")
        self._begin(command_id, points if len(points) > 1 else points * 2)

    def _begin(self, command_id, points):
        times, profiles = plan_profiles(points, self.speed_limits, self.acceleration_limits)
        if not all(isfinite(time) for time in times):
            raise ValueError("Profile duration must be finite.")
        state = self._variable
        state.command_id = command_id
        state.times = times
        state.profiles = profiles
        state.path_start = self.tNow
        state.segment = 0
        self._schedule_segment()

    def _schedule_segment(self):
        state = self._variable
        profiles = state.profiles[state.segment]
        state.target = tuple(axis.end for axis in profiles)
        state.started_at = self.tNow
        state.ends_at = state.path_start + state.times[state.segment + 1]
        phases = [tuple(axis.phases()) for axis in profiles]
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
        return next_time - model.tNow

    @staticmethod
    def _before_end(model, event):
        return model.tNow < model._variable.ends_at

    @staticmethod
    def _at_end(model, event):
        return model.tNow >= model._variable.ends_at

    def _at_waypoint(self, model, event):
        state = model._variable
        return self._at_end(model, event) and state.segment + 1 < len(state.profiles)

    def _is_final(self, model, event):
        return self._at_end(model, event) and not self._at_waypoint(model, event)

    @staticmethod
    def _advance_axes(model, event):
        state = model._variable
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
            samples = self._braking_samples(elapsed)
        else:
            profiles = state.profiles[state.segment]
            samples = (axis.at(axis.duration if time >= state.ends_at else elapsed) for axis in profiles)
        angles, velocities = zip(*samples)
        return angles, velocities

    def _braking_samples(self, elapsed):
        state = self._variable
        return tuple(brake_axis(angle, speed, limit, elapsed) for angle, speed, limit in zip(
            state.angles, state.brake_speeds, self.acceleration_limits
        ))

    def _start_braking(self, model, event):
        angles, velocities = model.joint_state(model.tNow)
        state = model._variable
        state.angles = angles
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
        model._variable.command_id = None


def main():
    from argparse import ArgumentParser
    from pathlib import Path

    from .trajectory import JOINT_NAMES, load_trajectory

    parser = ArgumentParser(description="Replay a timed joint path in the DEVSph robot.")
    parser.add_argument("trajectory", nargs="?", type=Path,
                        default=Path(__file__).with_name("transfer_trajectory.json"))
    parser.add_argument("--stop-at", type=float, help="Stop at this simulation time in seconds.")
    args = parser.parse_args()
    trajectory = load_trajectory(args.trajectory)
    robot = JointRobot("robot", trajectory.positions[0], (1.0,) * len(JOINT_NAMES))
    points = tuple(zip((tick / 1e9 for tick in trajectory.nanoseconds), trajectory.positions))
    robot.set_init_total_state(0)
    robot.Delta_x(PortValue("?path", (args.trajectory.stem, points)), 0)
    if args.stop_at is not None and not 0 <= args.stop_at <= robot._variable.times[-1]:
        parser.error("--stop-at must fall within the retimed trajectory.")

    def record(time, label, angles):
        pose = "  ".join(f"{angle:10.4f}" for angle in angles)
        print(f"{time:7.3f}  {label:14} {pose}  {', '.join(robot.joint_phases())}")

    print("Time (s)  Event          " + "  ".join(JOINT_NAMES) + " (rad)")
    record(0, "?path", robot.joint_angles(0))
    while robot.phase in {"Moving", "Braking"}:
        start = robot.tNow
        end = robot.tNext
        stop = robot.phase == "Moving" and args.stop_at is not None and args.stop_at <= end
        if stop:
            end = args.stop_at
        if end > start:
            midpoint = (start + end) / 2
            record(midpoint, "sample", robot.joint_angles(midpoint))
        if stop:
            robot.Delta_x(PortValue("?stop"), end)
            record(end, "?stop", robot.joint_angles(end))
            continue
        segment = robot._variable.segment
        output = robot.Delta_y(end)
        event = "waypoint" if segment != robot._variable.segment else "axis boundary"
        record(end, output.port if output else event, robot.joint_angles(end))


if __name__ == "__main__":
    main()
