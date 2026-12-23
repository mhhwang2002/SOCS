"""Circular fillets in Euclidean joint space, split at the waypoint events."""

from dataclasses import dataclass
from math import atan2, cos, hypot, isfinite, sin, sqrt, tan
from numbers import Real

from .joint_profile import plan_profiles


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
    """Two optional half-arcs surrounding an independently timed MoveJ axis."""
    index: int
    origin: float
    end: float
    left: _Arc | None
    right: _Arc | None
    left_speed: float
    right_speed: float
    straight: float
    start: float
    finish: float
    entry_speed: float
    cruise_speed: float
    exit_speed: float
    up: float
    down: float

    @property
    def arc_exit(self):
        return self.left.half_length / self.left_speed if self.left else 0.

    @property
    def duration(self):
        return self.arc_exit + self.straight + (
            self.right.half_length / self.right_speed if self.right else 0.)

    def phases(self):
        events = [0., self.arc_exit, self.arc_exit + self.up,
                  self.arc_exit + self.straight - self.down, self.arc_exit + self.straight]
        for t in sorted(set(events)):
            if t >= self.duration and self.duration:
                continue
            _, v = self.at(t)
            a = self.acceleration(t)
            if abs(a) < 1e-12:
                yield t, "Holding" if abs(v) < 1e-12 else "Cruising"
            else:
                yield t, "Accelerating" if abs(v) < 1e-12 or v*a > 0 else "Decelerating"

    def _state(self, t):
        if self.left and t < self.arc_exit:
            arc, speed, offset = self.left, self.left_speed, t
        elif self.right and t >= self.arc_exit + self.straight:
            arc, speed, offset = self.right, self.right_speed, t-self.duration
        else:
            x = t-self.arc_exit
            p = self.cruise_speed
            if x < self.up:
                a = (p-self.entry_speed)/self.up
                return self.start+x*(self.entry_speed+.5*a*x), self.entry_speed+a*x, a
            y = self.straight-x
            if self.down and y <= self.down:
                a = (self.exit_speed-p)/self.down
                return self.finish-y*(self.exit_speed-.5*a*y), self.exit_speed-a*y, a
            return self.start + p*x + .5*(self.entry_speed-p)*self.up, p, 0.
        q, tangent, curvature = arc.sample(self.index, offset*speed)
        return q, tangent*speed, curvature*speed**2

    def at(self, elapsed):
        q, v, _ = self._state(min(self.duration, max(0., elapsed)))
        return (self.end if elapsed >= self.duration else q), v

    def acceleration(self, elapsed):
        return self._state(elapsed)[2] if 0 <= elapsed < self.duration else 0.


def _minimum(distance, u, w, vmax, accel):
    """Fastest monotone axis with prescribed entry and exit speed magnitudes."""
    peak = min(vmax, sqrt(accel*distance + .5*(u*u+w*w)))
    if not peak:
        return 0.
    coast = max(0., distance - (peak*peak-.5*(u*u+w*w))/accel)
    return (2*peak-u-w)/accel + coast/peak


def _peak(distance, u, w, accel, duration):
    # Integrate a trapezoid with asymmetric ramp times (p-u)/a and (p-w)/a.
    # Use the smaller root, rationalized to retain accuracy on very short axes.
    b = accel*duration+u+w
    c = accel*distance+.5*(u*u+w*w)
    return max(u, w, 2*c/(b+sqrt(max(0., b*b-4*c)))) if b else 0.



def plan_rounded(points, speed_limits, acceleration_limits, radii, *, rounding=None):
    """Time-synchronize individual axes between constant-speed circular fillets."""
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
    if not count and points[-1][0] == 0:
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
    distances, straight = [], []
    for i, length in enumerate(lengths):
        pair = [a for a in arcs[i:i+2] if a]
        residual = length - sum(a.trim for a in pair)
        if residual < -1e-12 * length:
            raise ValueError(f"Requested radii do not fit between waypoints {i} and {i+1}.")
        straight.append(max(0., residual))
        distances.append(straight[-1] + sum(a.half_length for a in pair))
    # Bound each corner locally. No straight-leg cruise speed enters v²/R.
    rates = [s/t for s,t in zip(distances,durations)]
    speeds = [0.] * len(points)
    for i in range(1,len(points)-1):
        if through[i]:
            arc = arcs[i]
            speeds[i] = min(rates[i-1], rates[i], min(speed_limits),
                            sqrt(min(acceleration_limits)*arc.radius) if arc else float("inf"))

    # For a common time T, all moving axes must be able to cover their
    # distance without reversing. Cap tangent speeds by the local mean speed
    # of a rest-to-rest move for multi-axis legs. A single axis can use its
    # exact braking bound. Touching fillets share one tangent speed.
    for i,(s,d) in enumerate(zip(straight,directions)):
        if not s:
            continue
        moving = [(abs(x),v,a) for x,v,a in zip(d,speed_limits,acceleration_limits) if x]
        stop = max(_minimum(s*x,0.,0.,v,a) for x,v,a in moving)
        limit = s/stop if len(moving)>1 else sqrt(2*moving[0][2]*s)
        for k in (i,i+1):
            speeds[k] = min(speeds[k],limit)
    for indices in (range(len(lengths)), reversed(range(len(lengths)))):
        for i in indices:
            if not straight[i] and lengths[i]:
                speeds[i] = speeds[i+1] = min(speeds[i],speeds[i+1])

    profiles = []
    result = [0.]
    for i,(s,d,dt) in enumerate(zip(straight,directions,durations)):
        left,right = arcs[i:i+2]
        u,w = speeds[i:i+2]
        if (left and not u) or (right and not w):
            raise ValueError("No room to stop beside a rounded corner.")
        arc_time = (left.half_length/u if left else 0.) + (right.half_length/w if right else 0.)
        limits = list(zip(d,speed_limits,acceleration_limits))
        nominal = max(_minimum(lengths[i]*abs(x),0.,0.,v,a) for x,v,a in limits)
        # MoveJ seed times specify the untrimmed legs. Respect deliberately
        # slower waypoint schedules without stretching unrelated legs.
        requested = max(0.,dt-arc_time) if dt > nominal+1e-10 else 0.
        common = max(requested, max(_minimum(s*abs(x),u*abs(x),w*abs(x),v,a)
                                    for x,v,a in limits))
        axes = []
        for j,(x,v,a) in enumerate(limits):
            speed = _peak(s*abs(x),u*abs(x),w*abs(x),a,common)
            p = speed if x>=0 else -speed
            q0,q1 = positions[i][j],positions[i+1][j]
            axes.append(_RoundedAxis(
                j, left.midpoint[j] if left else q0, right.midpoint[j] if right else q1,
                left,right,u,w,common,
                q0+(left.trim*x if left else 0.), q1-(right.trim*x if right else 0.),
                u*x,p,w*x,abs(p-u*x)/a,abs(p-w*x)/a))
        profiles.append(tuple(axes))
        result.append(result[-1]+axes[0].duration)
    return tuple(result),tuple(profiles)
