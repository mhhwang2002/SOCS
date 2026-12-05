"""Compare whole-route reservations with release at actual segment completion."""

import argparse
from bisect import bisect_right
from math import inf, isfinite
from pathlib import Path

from socs.devs.CoupledDEVS import CoupledDEVS
from socs.devs.DEVS import DEVS
from socs.devs.TESEngin import TESEnginBase
from socs.devs.TESBase import PortValue
from socs.path_geometry import AABB, Sweep

ROUTES = {
    "A": ((-1.8, 0, 1), (0.8, 0, 1), (1.8, 0, 1)),
    "B": ((0, -1.4, 1), (0, 1.4, 1)),
}


def box_sweep(start, end):
    """Bound the sweep of a translating 0.2 m box along a straight segment."""
    lower = tuple(min(a, b) - 0.1 for a, b in zip(start, end))
    upper = tuple(max(a, b) + 0.1 for a, b in zip(start, end))
    return Sweep(3, (AABB(lower, upper),))


def route_sweeps(points):
    return tuple(box_sweep(start, end) for start, end in zip(points, points[1:]))


class Arm(DEVS):
    def __init__(self, name, durations):
        super().__init__(name)
        self.durations = durations
        self.add_input_ports("start")
        self.add_output_ports("passed")

    def set_initial_state(self):
        self.index, self.running = 0, False

    def tau(self):
        return self.durations[self.index] if self.running else inf

    def delta_x(self, event):
        self.running = True
        return True

    def delta_y(self):
        self.index += 1
        self.running = self.index < len(self.durations)
        return PortValue("passed", (self.name, self.index))

    def get_state(self):
        return self.index, self.running

    def set_state(self, state):
        self.index, self.running = state


class Controller(DEVS):
    def __init__(self, sweeps, occupancy, release_at_waypoint, conflict_index=None):
        super().__init__("controller")
        self.release_at_waypoint = release_at_waypoint
        self.sweeps = sweeps
        self.occupancy = occupancy
        self.conflict_index = conflict_index
        self.add_input_ports("passed", "profile")
        self.add_output_ports(*sweeps)

    def set_initial_state(self):
        self.pending = True
        self.progress = dict.fromkeys(self.sweeps, 0)
        self.fractions = dict.fromkeys(self.sweeps, 0.0)
        self.started = set()
        self.trace = []
        self.report_count = 0

    def tau(self):
        return 0.0 if self.pending else inf

    def delta_x(self, event):
        name, index, *detail = event.value
        self.report_count += 1
        if event.port == "profile":
            self.trace.append((self.tNow, detail[0], name, index))
            previous = self.active_piece(name)
            self.fractions[name] = index
            if previous == self.active_piece(name):
                return False
            self.pending = True
            return True
        self.progress[name] = index
        self.fractions[name] = 0.0
        self.trace.append((self.tNow, "passed", name, index))
        self.pending = True
        return True

    def reserved(self, name):
        index = self.progress[name]
        if name not in self.started or index == len(self.sweeps[name]):
            return (self.occupancy[name][index],)
        return self.sweeps[name][index if self.release_at_waypoint else 0:]

    def delta_y(self):
        self.pending = False
        starts = []
        for name, candidate in self.sweeps.items():
            if name in self.started:
                continue
            if any(self.blocked(name, candidate, other) for other in self.sweeps if other != name):
                continue
            self.started.add(name)
            self.trace.append((self.tNow, "start", name, 0))
            starts.append(PortValue(name, None))
        return starts

    def blocked(self, name, candidate, other):
        index = self.progress[other]
        if self.conflict_index is not None:
            _, conflicts, stopped = self.conflict_index
            if other not in self.started or index == len(self.sweeps[other]):
                return stopped[name, other][index]
            last = conflicts[name, other]
            return last is not None and (index, self.active_piece(other)) <= last
        return any(proposed.intersects(occupied)
                   for occupied in self.reserved(other) for proposed in candidate)

    def active_piece(self, name):
        counts, _, _ = self.conflict_index
        count = counts[name][self.progress[name]]
        return bisect_right(range(count), self.fractions[name], key=lambda piece: piece / count) - 1

    def get_state(self):
        return self.pending, dict(self.progress), dict(self.fractions), set(self.started), tuple(self.trace), self.report_count

    def set_state(self, state):
        self.pending, progress, fractions, started, trace, self.report_count = state
        self.fractions = dict(fractions)
        self.progress, self.started, self.trace = dict(progress), set(started), list(trace)


class MultiArmCell(CoupledDEVS):
    def __init__(self, release_at_waypoint, crossing_duration=2.0, *, articulated=False,
                 profile_reports=False, arms=None):
        super().__init__("cell")
        if articulated:
            from .articulated import arm_reservations

            sweeps, occupancy = arm_reservations(arms)
        else:
            sweeps = {name: route_sweeps(points) for name, points in ROUTES.items()}
            occupancy = {name: tuple(box_sweep(point, point) for point in points)
                         for name, points in ROUTES.items()}
        conflict_index = None
        if profile_reports:
            if not articulated or not release_at_waypoint:
                raise ValueError("PSensor reports require articulated waypoint release.")
            from .articulated import sweep_conflicts

            conflict_index = sweep_conflicts(sweeps, occupancy, arms)
        self.controller = Controller(sweeps, occupancy, release_at_waypoint, conflict_index)
        self.add_child(self.controller)
        durations_by_arm = {"A": (crossing_duration, 3.0), "B": (2.0,)}
        if arms is not None:
            durations_by_arm = {
                name: tuple((b - a) / 1_000_000_000 for a, b in zip(trajectory.nanoseconds, trajectory.nanoseconds[1:]))
                for name, (trajectory, _) in arms.items()
            }
        for name, durations in durations_by_arm.items():
            arm = Arm(name, durations)
            self.add_child(arm)
            self.add_couples(
                ((self.controller, name), (arm, "start")),
                ((arm, "passed"), (self.controller, "passed")),
            )
            if profile_reports:
                from .profile_sensor import PSensor, report_schedule

                counts, conflicts, _ = conflict_index
                clearances = [None] * len(durations)
                for (_, other), last in conflicts.items():
                    if other == name and last is not None:
                        index, piece = last
                        fraction = (piece + 1) / counts[name][index]
                        if fraction < 1:
                            clearances[index] = max(clearances[index] or 0, fraction)
                sensor = PSensor(name, report_schedule(durations, clearances))
                self.add_child(sensor)
                self.add_couples(
                    ((self.controller, name), (sensor, "start")),
                    ((arm, "passed"), (sensor, "passed")),
                    ((sensor, "progress"), (self.controller, "profile")),
                )


def run_simulation(release_at_waypoint, crossing_duration=2.0, *, articulated=False,
                   profile_reports=False, arms=None):
    cell = MultiArmCell(release_at_waypoint, crossing_duration, articulated=articulated,
                        profile_reports=profile_reports, arms=arms)
    engine = TESEnginBase(cell)
    engine.bVerbose = False
    while cell.tNext < inf:
        engine.execute_one_step()
    if any(cell.controller.progress[name] != len(sweeps)
           for name, sweeps in cell.controller.sweeps.items()):
        raise RuntimeError("The cell stopped with unfinished routes.")
    return cell.controller


def simulate(release_at_waypoint, crossing_duration=2.0, **options):
    return tuple(run_simulation(release_at_waypoint, crossing_duration, **options).trace)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--crossing-duration", type=float, default=2.0,
                        help="Seconds for arm A to pass the shared crossing.")
    parser.add_argument("--animate", choices=("profile", "waypoint", "whole-route"),
                        help="Replay the selected policy in 3D.")
    parser.add_argument("--articulated", action="store_true",
                        help="Use joint-trajectory OBB reservations.")
    parser.add_argument("--trajectory-a", type=Path, help="Imported joint trajectory for A.")
    parser.add_argument("--trajectory-b", type=Path, help="Imported joint trajectory for B.")
    args = parser.parse_args()
    arms = None
    if args.trajectory_a is not None or args.trajectory_b is not None:
        if args.trajectory_a is None or args.trajectory_b is None:
            parser.error("--trajectory-a and --trajectory-b must be supplied together.")
        from .articulated import arm_trajectories

        try:
            arms = arm_trajectories({"A": args.trajectory_a, "B": args.trajectory_b})
            if any(len(trajectory.positions) < 2 for trajectory, _ in arms.values()):
                raise ValueError("Each arm requires at least two trajectory points.")
        except (OSError, ValueError) as error:
            parser.error(str(error))
        args.articulated = True
    if not isfinite(args.crossing_duration) or args.crossing_duration <= 0:
        parser.error("--crossing-duration must be finite and positive.")
    if args.animate == "profile" and not args.articulated:
        parser.error("--animate profile requires --articulated.")
    if args.animate:
        from .viewer import play

        release = args.animate != "whole-route"
        profile = args.animate == "profile"
        trace = simulate(release, args.crossing_duration, articulated=args.articulated,
                         profile_reports=profile, arms=arms)
        play(ROUTES, trace, release, articulated=args.articulated, profile_reports=profile, arms=arms)
        return
    policies = [("Whole-route reservation", False, False), ("Waypoint release", True, False)]
    if args.articulated:
        policies.append(("Profile PSensor release", True, True))
    for title, release, profile in policies:
        controller = run_simulation(release, args.crossing_duration, articulated=args.articulated,
                                    profile_reports=profile, arms=arms)
        trace = controller.trace
        print(title)
        for time, event, arm, index in trace:
            print(f"  {time:5.2f} s  {arm} {event} {index:.3g}")
        print(f"  Makespan: {trace[-1][0]:.1f} s")
        print(f"  Reports received: {controller.report_count}")


if __name__ == "__main__":
    main()
