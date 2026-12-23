"""Time scaling and piecewise-constant acceleration for joint paths."""

from dataclasses import dataclass
from math import copysign, sqrt

RAMP = 0.25


@dataclass(frozen=True)
class AxisProfile:
    start: float
    end: float
    entry_speed: float
    cruise_speed: float
    exit_speed: float
    duration: float
    ramp_seconds: float | None = None

    @property
    def ramp(self):
        return RAMP * self.duration if self.ramp_seconds is None else self.ramp_seconds

    def phases(self):
        """Yield each distinct speed phase and its segment-relative start time."""
        if self.start == self.end:
            yield 0, "Holding"
            return
        entry = "Accelerating" if self.entry_speed != self.cruise_speed else "Cruising"
        yield 0, entry
        if entry != "Cruising" and self.ramp < self.duration / 2:
            yield self.ramp, "Cruising"
        if self.exit_speed != self.cruise_speed:
            yield self.duration - self.ramp, "Decelerating"

    def acceleration(self, elapsed):
        """Signed acceleration, using the outgoing phase at each boundary."""
        if not 0 <= elapsed < self.duration:
            return 0.0
        ramp = self.ramp
        if elapsed < ramp:
            return (self.cruise_speed - self.entry_speed) / ramp
        if elapsed >= self.duration - self.ramp:
            return (self.exit_speed - self.cruise_speed) / ramp
        return 0.0

    def at(self, elapsed):
        if elapsed <= 0 and self.duration:
            return self.start, self.entry_speed
        if elapsed >= self.duration:
            return self.end, self.exit_speed
        ramp = self.ramp
        if elapsed < ramp:
            velocity = self.entry_speed + (self.cruise_speed - self.entry_speed) * elapsed / ramp
            return self.start + (self.entry_speed + velocity) * elapsed / 2, velocity
        remaining = self.duration - elapsed
        if remaining < ramp:
            velocity = self.exit_speed + (self.cruise_speed - self.exit_speed) * remaining / ramp
            return self.end - (self.exit_speed + velocity) * remaining / 2, velocity
        ramp_distance = (self.entry_speed + self.cruise_speed) * ramp / 2
        return self.start + ramp_distance + self.cruise_speed * (elapsed - ramp), self.cruise_speed


def plan_profiles(points, speed_limits, acceleration_limits):
    """Preserve waypoint positions and stretch all requested intervals uniformly."""
    times, positions = zip(*points)
    durations = [end - start for start, end in zip(times, times[1:])]
    zero = (0,) * len(speed_limits)
    if durations == [0]:
        return times, (tuple(AxisProfile(a, b, 0, 0, 0, 0) for a, b in zip(*positions)),)

    secants = [
        tuple((b - a) / duration for a, b in zip(start, end))
        for start, end, duration in zip(positions, positions[1:], durations)
    ]
    velocities = [zero]
    for before, after in zip(secants, secants[1:]):
        velocities.append(tuple(
            copysign(min(abs(a), abs(b)), a)
            if a and b and (a > 0) == (b > 0) else 0
            for a, b in zip(before, after)
        ))
    velocities.append(zero)
    cruises = [
        tuple((slope - RAMP * (a + b) / 2) / (1 - RAMP)
              for slope, a, b in zip(segment, entry, exit))
        for segment, entry, exit in zip(secants, velocities, velocities[1:])
    ]
    scale = 1.0
    for duration, entry, cruise, exit in zip(durations, velocities, cruises, velocities[1:]):
        for a, c, b, vmax, amax in zip(entry, cruise, exit, speed_limits, acceleration_limits):
            acceleration = max(abs(c - a), abs(b - c)) / (RAMP * duration)
            scale = max(scale, abs(c) / vmax, sqrt(acceleration / amax))
    profiles = tuple(
        tuple(AxisProfile(a, b, v0 / scale, vc / scale, v1 / scale, duration * scale)
              for a, b, v0, vc, v1 in zip(start, end, entry, cruise, exit))
        for start, end, entry, cruise, exit, duration in zip(
            positions, positions[1:], velocities, cruises, velocities[1:], durations
        )
    )
    return tuple(time * scale for time in times), profiles


def brake_axis(position, velocity, acceleration_limit, elapsed):
    """Sample one axis under constant braking up to its own stop time."""
    duration = abs(velocity) / acceleration_limit
    elapsed = min(max(0, elapsed), duration)
    speed = copysign(max(0, abs(velocity) - acceleration_limit * elapsed), velocity)
    return position + (velocity + speed) * elapsed / 2, speed
