from dataclasses import dataclass
from math import hypot, isclose, isfinite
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

    @classmethod
    def from_center_size(cls, center, size):
        """Construct axis-aligned bounds from a center and full side lengths."""
        axes = tuple((value, side / 2) for value, side in zip(center, size, strict=True))
        return cls(tuple(value - half for value, half in axes),
                   tuple(value + half for value, half in axes))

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
        if isinstance(other, OBB):
            return other.intersects(self, tolerance)
        if not isinstance(other, AABB):
            raise TypeError("AABB intersection requires another AABB backend region.")
        if self.dimension != other.dimension:
            raise ValueError("Region dimensions differ.")
        if not isfinite(tolerance) or tolerance < 0:
            raise ValueError("Invalid tolerance.")
        return all(a <= d + tolerance and c <= b + tolerance
                   for a, b, c, d in zip(self.lower, self.upper,
                                         other.lower, other.upper))


_WORLD_AXES = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


@dataclass(frozen=True)
class OBB:
    """A 3D box with orthonormal axes and nonnegative half sizes."""

    center: Vector
    axes: tuple[Vector, Vector, Vector]
    half_sizes: Vector

    def __post_init__(self):
        center = _vector(self.center)
        axes = tuple(_vector(axis) for axis in self.axes)
        half_sizes = _vector(self.half_sizes)
        if (len(center) != 3 or len(axes) != 3 or any(len(axis) != 3 for axis in axes)
                or len(half_sizes) != 3 or min(half_sizes) < 0):
            raise ValueError("Invalid 3D box dimensions.")
        if any(not isclose(_dot(a, b), float(i == j), rel_tol=0.0, abs_tol=1e-10)
               for i, a in enumerate(axes) for j, b in enumerate(axes)):
            raise ValueError("Box axes must be orthonormal.")
        object.__setattr__(self, "center", center)
        object.__setattr__(self, "axes", axes)
        object.__setattr__(self, "half_sizes", half_sizes)

    @property
    def dimension(self):
        return 3

    def intersects(self, other, tolerance=0.0):
        if isinstance(other, AABB):
            if other.dimension != 3:
                raise ValueError("Region dimensions differ.")
            other = OBB(tuple((a + b) / 2 for a, b in zip(other.lower, other.upper)),
                        _WORLD_AXES, tuple((b - a) / 2 for a, b in zip(other.lower, other.upper)))
        if not isinstance(other, OBB):
            raise TypeError("OBB intersection requires an OBB or AABB.")
        if not isfinite(tolerance) or tolerance < 0:
            raise ValueError("Invalid tolerance.")
        offset = tuple(b - a for a, b in zip(self.center, other.center))
        directions = (*self.axes, *other.axes, *(_cross(a, b) for a in self.axes for b in other.axes))
        for direction in directions:
            length = hypot(*direction)
            if length <= 1e-12:
                continue
            radius = sum(size * abs(_dot(axis, direction))
                         for box in (self, other) for axis, size in zip(box.axes, box.half_sizes))
            if abs(_dot(offset, direction)) > radius + length * (tolerance + 1e-12):
                return False
        return True
