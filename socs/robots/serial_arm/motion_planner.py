"""Joint-space planning without DEVS events or simulation state."""

from math import copysign, isfinite, sqrt

from .joint_profile import AxisProfile, plan_profiles
from .rounded_path import plan_rounded
from .trajectory import JointTrajectory


class MotionPlanner:
    def __init__(self, speed_limits, acceleration_limits=None):
        self.speed_limits = tuple(speed_limits)
        self.acceleration_limits = (
            (4.0,) * len(self.speed_limits) if acceleration_limits is None
            else tuple(acceleration_limits)
        )
        if not self.speed_limits or len(self.speed_limits) != len(self.acceleration_limits):
            raise ValueError("Provide speed and acceleration limits for every joint.")
        if not all(isfinite(x) and x > 0 for x in self.speed_limits + self.acceleration_limits):
            raise ValueError("Joint limits must be finite and positive.")

    def _angles(self, angles):
        values = tuple(angles)
        if len(values) != len(self.speed_limits) or not all(map(isfinite, values)):
            raise ValueError("Provide a finite target angle for each joint.")
        return values

    def move(self, start, target):
        """Plan a synchronized point-to-point move from rest."""
        start, target = self._angles(start), self._angles(target)
        def minimum(distance, speed, accel):
            if distance <= speed * speed / accel:
                return 2 * sqrt(distance / accel)
            return distance / speed + speed / accel

        duration = max(minimum(abs(b-a), v, acc) for a, b, v, acc in
                       zip(start, target, self.speed_limits, self.acceleration_limits))
        if not isfinite(duration):
            raise ValueError("Joint move duration must be finite.")
        axes = []
        for a, b, acc in zip(start, target, self.acceleration_limits):
            # Solve d = acc * ramp * (duration - ramp) using the stable small root.
            distance = abs(b-a)
            disc = max(0., duration**2 - 4 * distance / acc)
            ramp = 2 * distance / acc / (duration + sqrt(disc)) if distance else 0.
            speed = copysign(acc * ramp, b-a)
            axes.append(AxisProfile(a, b, 0., speed, 0., duration, ramp))
        return JointTrajectory(start, (0., duration), (tuple(axes),),
                               self.speed_limits, self.acceleration_limits)

    move_joint = move

    def move_linear(self, start, end, *, seed, ik, speed, acceleration, samples=64, limits=None):
        """MoveL between XYZ points. ik(xyz, previous_q) preserves tool orientation.

        Use consistent distance/second units. Supply joint position limits in radians.
        Joint interpolation between IK samples approximates the Cartesian line.
        """
        from .linear_motion import linear
        return linear(self, start, end, seed, ik, speed, acceleration, samples, limits)

    def path(self, waypoints, radii=None, *, rounding=None):
        """Plan (seconds, angles) pairs starting at zero.

        Omit both options for legacy interpolation. Specify either radii in rad
        or rounding in percent (100 trims half the shorter joint-space edge).
        Each accepts a scalar or one value per interior point. Zero stops.
        """
        points = tuple((time, self._angles(q)) for time, q in waypoints)
        if not points or points[0][0] != 0:
            raise ValueError("The path must start at time zero.")
        for (a, _), (b, _) in zip(points, points[1:]):
            if not isfinite(b) or b <= a:
                raise ValueError("Path timestamps must be finite and strictly increasing.")
        if len(points) == 1:
            points *= 2
        if radii is None and rounding is None:
            times, profiles = plan_profiles(points, self.speed_limits, self.acceleration_limits)
        else:
            times, profiles = plan_rounded(
                points, self.speed_limits, self.acceleration_limits, radii, rounding=rounding
            )
        if not all(map(isfinite, times)):
            raise ValueError("Profile duration must be finite.")
        return JointTrajectory(points[0][1], times, profiles, self.speed_limits, self.acceleration_limits)
