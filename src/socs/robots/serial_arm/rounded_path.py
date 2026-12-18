"""Circular fillets in Euclidean joint space, split at the waypoint events."""

from dataclasses import dataclass
from math import atan2, cos, hypot, isfinite, sin, sqrt, tan
from numbers import Real

from .joint_profile import AxisProfile, RAMP, plan_profiles


@dataclass(frozen=True)
class _Arc:
    midpoint: tuple
    tangent: tuple
    normal: tuple
    radius: float
    trim: float
    half_length: float

    def sample(self, i, distance):
        angle = distance / self.radius
        u, n = self.tangent[i], self.normal[i]
        position = self.midpoint[i] + self.radius * (
            sin(angle) * u + 2 * sin(angle / 2) ** 2 * n
        )
        tangent = cos(angle) * u + sin(angle) * n
        curvature = (cos(angle) * n - sin(angle) * u) / self.radius
        return position, tangent, curvature


def _corner(point, incoming, outgoing, value, index, max_trim):
    """Return the arc and whether through motion is possible."""
    if not value:
        return None, False
    if not any(incoming) or not any(outgoing):
        raise ValueError(f"Waypoint {index} borders a dwell. Use radius 0.")
    plus = tuple(a + b for a, b in zip(incoming, outgoing))
    minus = tuple(b - a for a, b in zip(incoming, outgoing))
    p, m = hypot(*plus), hypot(*minus)
    if p < 1e-10:  # Reversal
        raise ValueError(f"Waypoint {index} reverses direction. Use radius 0.")
    if m < 1e-10:  # Straight
        return None, True
    half = atan2(m, p)
    if max_trim is None:
        radius = value
        trim = radius * (m / p)
    else:
        trim = max_trim * (value / 100)
        radius = trim * (p / m)  # cotangent of the half-turn angle
    tangent = tuple(x / p for x in plus)
    normal = tuple(x / m for x in minus)
    offset = trim * tan(half / 2)
    midpoint = tuple(q + offset * n for q, n in zip(point, normal))
    return _Arc(midpoint, tangent, normal, radius, trim, radius * half), True


@dataclass(frozen=True)
class _RoundedAxis:
    index: int
    origin: float
    end: float
    direction: float
    left: _Arc | None
    right: _Arc | None
    travel: AxisProfile

    @property
    def duration(self):
        return self.travel.duration

    def phases(self):
        if self.direction or any(
            arc and (arc.tangent[self.index] or arc.normal[self.index])
            for arc in (self.left, self.right)
        ):
            yield from self.travel.phases()
        else:
            yield 0, "Holding"

    def _geometry(self, s):
        """Position and first two derivatives with respect to path length."""
        remaining = self.travel.end - s
        if self.left and s < self.left.half_length:
            return self.left.sample(self.index, s)
        if self.right and remaining <= self.right.half_length:
            return self.right.sample(self.index, -remaining)
        if self.left:
            s += self.left.trim - self.left.half_length
        return self.origin + s * self.direction, self.direction, 0.0

    def at(self, elapsed):
        s, speed = self.travel.at(elapsed)
        q, tangent, _ = self._geometry(s)
        return (self.end if elapsed >= self.duration else q), tangent * speed

    def acceleration(self, elapsed):
        s, speed = self.travel.at(elapsed)
        _, tangent, curvature = self._geometry(s)
        return tangent * self.travel.acceleration(elapsed) + curvature * speed ** 2


def plan_rounded(points, speed_limits, acceleration_limits, radii, *, rounding=None):
    """Retain relative waypoint times with a uniform, conservative time stretch."""
    count = len(points) - 2
    if rounding is not None and radii is not None:
        raise ValueError("Specify either radii or rounding, not both.")
    spec = rounding if rounding is not None else radii
    scalar = isinstance(spec, Real)
    values = (spec,) if scalar else tuple(spec)
    if not scalar and len(values) != count:
        raise ValueError("Provide one value per interior waypoint.")
    for value in values:
        if not isinstance(value, Real) or not isfinite(value) or value < 0:
            raise ValueError("Rounding and radius values must be finite and nonnegative.")
        if rounding is not None and value > 100:
            raise ValueError("Rounding must be between 0 and 100 percent.")
    if scalar:
        values *= count
    if not count:
        return plan_profiles(points, speed_limits, acceleration_limits)

    times, positions = zip(*points)
    durations = [b - a for a, b in zip(times, times[1:])]
    lengths, directions = [], []
    for start, end in zip(positions, positions[1:]):
        delta = tuple(b - a for a, b in zip(start, end))
        length = hypot(*delta)
        lengths.append(length)
        directions.append(tuple(d / length if length else 0 for d in delta))

    arcs, through = [None], [False]
    for i, value in enumerate(values, 1):
        max_trim = min(lengths[i-1], lengths[i]) / 2 if rounding is not None else None
        arc, moving = _corner(positions[i], directions[i-1], directions[i], value, i, max_trim)
        arcs.append(arc)
        through.append(moving)
    arcs.append(None)
    through.append(False)
    distances = []
    for i, length in enumerate(lengths):
        pair = [a for a in arcs[i:i+2] if a]
        straight = length - sum(a.trim for a in pair)
        if straight < -1e-12 * length:
            raise ValueError(f"Requested radii do not fit between waypoints {i} and {i+1}.")
        distances.append(max(0, straight) + sum(a.half_length for a in pair))
    rates = [s / t for s, t in zip(distances, durations)]
    speeds = [min(rates[i-1], rates[i]) if moving else 0
              for i, moving in enumerate(through)]
    scale = 1.0
    cruises = []
    for i, (rate, dt) in enumerate(zip(rates, durations)):
        v0, v1 = speeds[i:i+2]
        cruise = (rate - RAMP * (v0 + v1) / 2) / (1 - RAMP)
        cruises.append(cruise)
        # Unit tangent and normal components are bounded by one on every axis.
        tangential = max(cruise - v0, cruise - v1) / (RAMP * dt)
        curvature = max((1 / a.radius for a in arcs[i:i+2] if a), default=0)
        accel = tangential + cruise ** 2 * curvature
        scale = max(scale, cruise / min(speed_limits), sqrt(accel / min(acceleration_limits)))

    profiles = []
    for i, dt in enumerate(durations):
        travel = AxisProfile(0, distances[i], speeds[i] / scale, cruises[i] / scale,
                             speeds[i+1] / scale, dt * scale)
        left, right = arcs[i:i+2]
        target = right.midpoint if right else positions[i+1]
        profiles.append(tuple(
            _RoundedAxis(j, q, target[j], directions[i][j], left, right, travel)
            for j, q in enumerate(positions[i])
        ))
    return tuple(t * scale for t in times), tuple(profiles)
