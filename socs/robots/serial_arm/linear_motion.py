"""Fixed-orientation Cartesian interpolation with globally retimed IK samples."""
from dataclasses import dataclass
from math import dist, isfinite, sqrt

from .trajectory import JointTrajectory


@dataclass(frozen=True)
class LinearTrajectory(JointTrajectory):
    ramp: float

    def progress(self, elapsed):
        """Fraction of TCP stroke, also usable for synchronized tooling."""
        return fraction(elapsed, self.duration, self.ramp)


def fraction(t, duration, ramp):
    if t <= 0:
        return 0.
    if t >= duration:
        return 1.
    if t > duration/2:
        return 1 - fraction(duration-t, duration, ramp)
    return (t*t/(2*ramp) if t < ramp else t-ramp/2)/(duration-ramp)


@dataclass(frozen=True)
class HermiteAxis:
    """A smooth joint span. The knots do not trigger stops or extra ramps."""
    start: float
    end: float
    entry_speed: float
    exit_speed: float
    duration: float

    def coefficients(self):
        slope = (self.end-self.start)/self.duration
        return (3*slope-2*self.entry_speed-self.exit_speed,
                self.entry_speed+self.exit_speed-2*slope)

    def at(self, t):
        if t <= 0:
            return self.start, self.entry_speed
        if t >= self.duration:
            return self.end, self.exit_speed
        u = t/self.duration
        b,c = self.coefficients()
        return (self.start+t*(self.entry_speed+u*(b+c*u)),
                self.entry_speed+u*(2*b+3*c*u))

    def acceleration(self, t):
        b,c = self.coefficients()
        return (2*b+6*c*t/self.duration)/self.duration

    def peaks(self):
        b,c = self.coefficients()
        speed = max(abs(self.entry_speed),abs(self.exit_speed))
        if c and 0 < -b/(3*c) < 1:
            speed = max(speed,abs(self.entry_speed-b*b/(3*c)))
        return speed, max(abs(2*b),abs(2*b+6*c))/self.duration

    def phases(self):
        yield 0., "Holding" if self.peaks()[0]==0 else "Moving"


def linear(planner, start, end, seed, ik, speed, acceleration, samples, limits):
    start, end = tuple(start), tuple(end)
    if len(start)!=3 or len(end)!=3 or not all(map(isfinite, start+end)):
        raise ValueError("TCP endpoints must be finite XYZ positions.")
    if not all(isfinite(x) and x>0 for x in (speed, acceleration)) or samples<2:
        raise ValueError("Use positive TCP limits and at least two intervals.")
    seed = planner._angles(seed)
    limits = tuple(limits) if limits is not None else ((-float("inf"),float("inf")),)*len(seed)
    if len(limits)!=len(seed):
        raise ValueError("Provide limits for each joint.")

    def solve(s, previous):
        point = tuple(a+s*(b-a) for a,b in zip(start,end))
        q = ik(point, previous)
        if q is None:
            raise ValueError("Unreachable TCP position")
        q = planner._angles(q)
        if any(not lo<=v<=hi for v,(lo,hi) in zip(q,limits)):
            raise ValueError("IK outside joint limits")
        return q

    length = dist(start,end)
    q = solve(0.,seed)
    if length==0:
        return LinearTrajectory(q,(0.,0.),planner.move(q,q).profiles,planner.speed_limits,
                                planner.acceleration_limits,0.)
    ramp = min(speed/acceleration,sqrt(length/acceleration))
    duration = max(2*ramp,ramp+length/speed)
    # Include the TCP phase boundaries exactly, avoiding tiny duplicate spans.
    times = sorted({0.,ramp,duration-ramp,duration} |
                   {i*duration/samples for i in range(1,samples)
                    if min(abs(i*duration/samples-t) for t in (ramp,duration-ramp))>1e-10*duration})
    points, velocities = [], []
    for t in times:
        s = fraction(t,duration,ramp)
        q = solve(s,q)
        points.append(q)
        if t==0 or t==duration:
            velocities.append((0.,)*len(q))
        else:
            h = min(1e-5,s,1-s)
            rate = min(1.,t/ramp,(duration-t)/ramp)/(duration-ramp)
            velocities.append(tuple((b-a)*rate/(2*h) for a,b in
                                    zip(solve(s-h,q),solve(s+h,q))))
    spans = []
    scale = 1.
    for i,(t,u) in enumerate(zip(times,times[1:])):
        axes = []
        for j,(a,b) in enumerate(zip(points[i],points[i+1])):
            axis = HermiteAxis(a,b,velocities[i][j],velocities[i+1][j],u-t)
            # Bezier control hull bounds the entire cubic, including overshoot.
            lo,hi = limits[j]
            if not all(lo<=v<=hi for v in (a+axis.entry_speed*(u-t)/3,b-axis.exit_speed*(u-t)/3)):
                raise ValueError("MoveL joint span exceeds position bounds")
            v,acc = axis.peaks()
            scale = max(scale,v/planner.speed_limits[j],sqrt(acc/planner.acceleration_limits[j]))
            axes.append(axis)
        spans.append(axes)
    profiles = tuple(tuple(HermiteAxis(a.start,a.end,a.entry_speed/scale,a.exit_speed/scale,
                                      a.duration*scale) for a in axes) for axes in spans)
    return LinearTrajectory(points[0],tuple(t*scale for t in times),profiles,
                            planner.speed_limits,planner.acceleration_limits,ramp*scale)
