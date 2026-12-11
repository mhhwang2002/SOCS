"""Conservative 26-DOP enclosures for continuously moving robot boxes."""

from dataclasses import dataclass
from math import hypot

from .regions import OBB


def directions():
    # Axis-aligned planes first, then diagonal planes. Opposite normals share
    # a lower/upper pair so each part is represented by 26 contiguous scalars.
    yield from ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
    for x in (-1, 0, 1):
        for y in (-1, 0, 1):
            for z in (-1, 0, 1):
                direction = (x, y, z)
                if sum(v != 0 for v in direction) < 2 or next(v for v in direction if v) < 0:
                    continue
                length = hypot(*direction)
                yield tuple(v / length for v in direction)


DIRECTIONS = tuple(directions())


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def projection(box, direction):
    center = dot(box.center, direction)
    radius = sum(size * abs(dot(axis, direction)) for size, axis in zip(box.half_sizes, box.axes))
    return center - radius, center + radius


def box_intervals(box):
    return tuple(bound for direction in DIRECTIONS for bound in projection(box, direction))


def enclose_endpoints(first, second, padding):
    return tuple(bound for i in range(0, len(first), 2)
                 for bound in (min(first[i], second[i]) - padding,
                               max(first[i + 1], second[i + 1]) + padding))


def may_intersect(first, second):
    """Conservative separating-plane filter over flat projection arrays."""
    for i in range(0, len(DIRECTIONS) * 2, 2):
        if first[i + 1] < second[i] or second[i + 1] < first[i]:
            return False
    return True


@dataclass(frozen=True)
class SweptPart:
    intervals: tuple[float, ...]
    first: OBB
    last: OBB
    padding: float

    def projection(self, direction):
        a, b = projection(self.first, direction)
        c, d = projection(self.last, direction)
        margin = self.padding * hypot(*direction)
        return min(a, c) - margin, max(b, d) + margin


def axes_for_pair(a, b):
    yield from a.axes
    yield from b.axes
    for x, y, z in a.axes:
        for u, v, w in b.axes:
            yield y*w - z*v, z*u - x*w, x*v - y*u


def parts_may_intersect(first, second):
    if not may_intersect(first.intervals, second.intervals):
        return False
    # Add valid separating planes from endpoint orientations only when the
    # fixed-direction filter is inconclusive. Support bounds still include
    # each part's full interpolation margin on every added plane.
    for left, right in ((first.first, second.first), (first.last, second.last)):
        for direction in axes_for_pair(left, right):
            if hypot(*direction) < 1e-12:
                continue
            a, b = first.projection(direction)
            c, d = second.projection(direction)
            if b < c or d < a:
                return False
    return True


def sweeps_may_intersect(first, second):
    return any(parts_may_intersect(a, b) for a in first for b in second)
