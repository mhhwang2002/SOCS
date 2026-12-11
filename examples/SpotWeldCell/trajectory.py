"""Read a position-only ROS 2 JointTrajectory represented as JSON."""

from bisect import bisect_right
from dataclasses import dataclass
from json import load
from math import isfinite

JOINT_NAMES = ("base_yaw", "shoulder_pitch", "elbow_pitch")


@dataclass(frozen=True)
class JointTrajectory:
    nanoseconds: tuple[int, ...]
    positions: tuple[tuple[float, ...], ...]

    @property
    def duration(self):
        return self.nanoseconds[-1] / 1_000_000_000

    def at(self, seconds):
        tick = seconds * 1_000_000_000
        index = bisect_right(self.nanoseconds, tick)
        if index == 0:
            return self.positions[0]
        if index == len(self.positions):
            return self.positions[-1]
        start, end = self.nanoseconds[index - 1:index + 1]
        fraction = (tick - start) / (end - start)
        return tuple(a + (b - a) * fraction
                     for a, b in zip(self.positions[index - 1], self.positions[index]))


def load_trajectory(path):
    with path.open(encoding="utf-8") as stream:
        return parse_trajectory(load(stream))


def parse_trajectory(data):
    if not isinstance(data, dict):
        raise ValueError("Expected a JointTrajectory JSON object.")
    names = data.get("joint_names")
    if (not isinstance(names, list) or len(names) != len(JOINT_NAMES)
            or any(name not in names for name in JOINT_NAMES)):
        raise ValueError(f"Expected joint names {', '.join(JOINT_NAMES)}.")
    order = [names.index(name) for name in JOINT_NAMES]
    points = data.get("points")
    if not isinstance(points, list) or not points:
        raise ValueError("A trajectory needs at least one point.")

    times, samples = [], []
    for point in points:
        if not isinstance(point, dict):
            raise ValueError("Expected an object for each trajectory point.")
        if any(point.get(field) for field in ("velocities", "accelerations", "effort")):
            raise ValueError("This viewer accepts position-only trajectory points.")
        stamp = point.get("time_from_start")
        if not isinstance(stamp, dict):
            raise ValueError("Each point requires a time_from_start object.")
        sec, nanosec = stamp.get("sec"), stamp.get("nanosec")
        if type(sec) is not int or type(nanosec) is not int or sec < 0 or not 0 <= nanosec < 1_000_000_000:
            raise ValueError("Invalid time_from_start.")
        tick = sec * 1_000_000_000 + nanosec
        if (not times and tick != 0) or (times and tick <= times[-1]):
            raise ValueError("Trajectory times must start at zero and increase strictly.")
        positions = point.get("positions")
        if (not isinstance(positions, list) or len(positions) != len(order)
                or any(type(value) not in (int, float) or not isfinite(value) for value in positions)):
            raise ValueError("Each point needs three finite joint positions in radians.")
        times.append(tick)
        samples.append(tuple(positions[index] for index in order))
    return JointTrajectory(tuple(times), tuple(samples))
