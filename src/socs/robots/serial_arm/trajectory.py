"""Time-indexed joint motion, independent of the simulation clock."""

from bisect import bisect_right
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class JointTrajectory:
    """A planned path with elapsed times in seconds and joint angles in radians."""

    start: tuple
    times: tuple
    profiles: tuple
    speed_limits: tuple
    acceleration_limits: tuple

    @property
    def duration(self):
        return self.times[-1]

    def _segment(self, elapsed):
        if not isfinite(elapsed):
            raise ValueError("Elapsed time must be finite.")
        elapsed = min(self.duration, max(0, elapsed))
        index = min(bisect_right(self.times, elapsed) - 1, len(self.profiles) - 1)
        axes = self.profiles[index]
        offset = elapsed - self.times[index]
        if elapsed == self.duration:
            offset = axes[0].duration
        return axes, offset

    def at(self, elapsed):
        """Return (angles, velocities), holding the endpoints outside the path."""
        axes, offset = self._segment(elapsed)
        return tuple(zip(*(axis.at(offset) for axis in axes)))

    def position(self, elapsed):
        return self.at(elapsed)[0]

    def velocity(self, elapsed):
        return self.at(elapsed)[1]

    def acceleration(self, elapsed):
        """Signed joint accelerations in rad/s², right-hand values at switches."""
        axes, offset = self._segment(elapsed)
        if elapsed < 0 or elapsed >= self.duration:
            return (0.0,) * len(axes)
        return tuple(axis.acceleration(offset) for axis in axes)

    def joint_phases(self, elapsed):
        """Classify each joint by change in speed magnitude at elapsed seconds.

        A joint departing rest or reversing with nonzero acceleration speeds up.
        Values within 1e-12 of zero in rad/s or rad/s² count as zero.
        """
        def classify(v, a):
            if abs(a) <= 1e-12:
                return "Holding" if abs(v) <= 1e-12 else "Cruising"
            if abs(v) <= 1e-12 or (v > 0) == (a > 0):
                return "Accelerating"
            return "Decelerating"

        return tuple(classify(v, a) for v, a in zip(self.velocity(elapsed), self.acceleration(elapsed)))

    def arc_exit_offset(self, index):
        """Time from the waypoint midpoint to the outgoing arc tangent point."""
        axis = self.profiles[index][0]
        arc = getattr(axis, "left", None)
        if arc is None:
            return 0.
        lo, hi = 0., axis.duration
        for _ in range(52):
            mid = (lo+hi)/2
            if axis.travel.at(mid)[0] < arc.half_length:
                lo = mid
            else:
                hi = mid
        return hi

    def target(self, index):
        return tuple(axis.end for axis in self.profiles[index])

    def phases(self, index):
        """Scheduled DEVS boundaries for a segment. Use joint_phases for sampling."""
        return tuple(tuple(axis.phases()) for axis in self.profiles[index])
