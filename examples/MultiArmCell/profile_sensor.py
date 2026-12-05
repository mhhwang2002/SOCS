"""Analytically scheduled progress reports for the shared joint profile."""

from math import inf

from socs.devs.DEVS import DEVS
from socs.devs.TESBase import PortValue

from examples.RMFS.motion import StraightProfile


PROFILE = StraightProfile(1.0, acceleration=4.0, deceleration=4.0, speed=1.2)


def report_schedule(segment_durations, clearances):
    """Schedule interior profile boundaries and conflict-clearance points."""
    boundaries = (PROFILE.peak / PROFILE.acceleration, PROFILE.brake_start)
    schedule = []
    for duration, clear in zip(segment_durations, clearances):
        reports = {PROFILE.distance_at(time): ("phase", time) for time in boundaries}
        if clear is not None:
            reports[clear] = ("clearance", PROFILE.time_at_distance(clear))
        schedule.append(tuple((time * duration / PROFILE.duration, fraction, kind)
                              for fraction, (kind, time) in sorted(reports.items())))
    return tuple(schedule)


class PSensor(DEVS):
    """One logical sensor per arm, reporting the common path progress."""

    def __init__(self, arm, schedule):
        super().__init__(f"sensor_{arm}")
        self.arm = arm
        self.schedule = schedule
        self.add_input_ports("start", "passed")
        self.add_output_ports("progress")

    def set_initial_state(self):
        self.segment, self.report, self.segment_start = -1, 0, 0.0

    def tau(self):
        if 0 <= self.segment < len(self.schedule) and self.report < len(self.schedule[self.segment]):
            offset = self.schedule[self.segment][self.report][0]
            return max(0.0, self.segment_start + offset - self.tNow)
        return inf

    def delta_x(self, event):
        self.segment = 0 if event.port == "start" else event.value[1]
        self.report = 0
        self.segment_start = self.tNow
        return True

    def delta_y(self):
        _, fraction, kind = self.schedule[self.segment][self.report]
        self.report += 1
        return PortValue("progress", (self.arm, fraction, kind))

    def get_state(self):
        return self.segment, self.report, self.segment_start

    def set_state(self, state):
        self.segment, self.report, self.segment_start = state
