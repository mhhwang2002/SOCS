from dataclasses import dataclass
from functools import cached_property
from math import isfinite

from .regions import AABB, Region


def any_sweep_intersection(pairs, *, intersects=None, tolerance=0.0):
    """Test occupancy pairs in caller order and stop on the first overlap."""
    if intersects is None:
        return any(left.intersects(right, tolerance) for left, right in pairs)
    return any(intersects(left, right) for left, right in pairs)


@dataclass(frozen=True)
class Sweep:
    dimension: int
    regions: tuple[Region, ...]

    def __post_init__(self):
        object.__setattr__(self, "regions", tuple(self.regions))
        if self.dimension < 1 or any(r.dimension != self.dimension for r in self.regions):
            raise ValueError("Sweep region dimensions must agree.")

    @cached_property
    def rectangles_2d(self):
        if self.dimension != 2 or not self.regions or any(type(r) is not AABB for r in self.regions):
            return None
        boxes = tuple((*r.lower, *r.upper) for r in self.regions)
        return (min(b[0] for b in boxes), min(b[1] for b in boxes),
                max(b[2] for b in boxes), max(b[3] for b in boxes)), boxes

    def intersects(self, other, tolerance=0.0):
        if self.dimension != other.dimension:
            raise ValueError("Sweep dimensions differ.")
        first, second = self.rectangles_2d, other.rectangles_2d
        if first is not None and second is not None and isfinite(tolerance) and tolerance >= 0:
            (ax, ay, bx, by), left = first
            (cx, cy, dx, dy), right = second
            if ax > dx + tolerance or cx > bx + tolerance or ay > dy + tolerance or cy > by + tolerance:
                return False
            for ax, ay, bx, by in left:
                for cx, cy, dx, dy in right:
                    if (ax <= dx + tolerance and cx <= bx + tolerance
                            and ay <= dy + tolerance and cy <= by + tolerance):
                        return True
            return False
        return any(a.intersects(b, tolerance) for a in self.regions for b in other.regions)
