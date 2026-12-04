from dataclasses import dataclass
from math import isfinite
from typing import Protocol

from ._vector import Vector, _vector


class Region(Protocol):
    @property
    def dimension(self) -> int: ...

    def intersects(self, other: "Region", tolerance: float = 0.0) -> bool: ...


@dataclass(frozen=True)
class AABB:
    lower: Vector
    upper: Vector

    def __post_init__(self):
        object.__setattr__(self, "lower", _vector(self.lower))
        object.__setattr__(self, "upper", _vector(self.upper))
        if len(self.lower) != len(self.upper) or any(
                a > b for a, b in zip(self.lower, self.upper)):
            raise ValueError("Invalid box bounds.")

    @property
    def dimension(self):
        return len(self.lower)

    def intersects(self, other, tolerance=0.0):
        if not isinstance(other, AABB):
            raise TypeError("AABB intersection requires another AABB backend region.")
        if self.dimension != other.dimension:
            raise ValueError("Region dimensions differ.")
        if not isfinite(tolerance) or tolerance < 0:
            raise ValueError("Invalid tolerance.")
        return all(a <= d + tolerance and c <= b + tolerance
                   for a, b, c, d in zip(self.lower, self.upper,
                                         other.lower, other.upper))
