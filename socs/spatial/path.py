from dataclasses import dataclass
from math import isfinite

from ._vector import Vector, _vector


@dataclass(frozen=True, order=True)
class PathPosition:
    """Canonical progress: vertex k is (k, 0); interior is (k, ratio)."""

    segment: int
    ratio: float = 0.0

    def __post_init__(self):
        if not isinstance(self.segment, int) or self.segment < 0:
            raise ValueError("Segment index must be a nonnegative integer.")
        if not isfinite(self.ratio) or not 0 <= self.ratio <= 1:
            raise ValueError("Ratio must be in [0, 1].")
        if self.ratio == 1:
            object.__setattr__(self, "segment", self.segment + 1)
            object.__setattr__(self, "ratio", 0.0)


@dataclass(frozen=True)
class Path:
    name: str
    vertices: tuple[Vector, ...]

    def __post_init__(self):
        vertices = tuple(_vector(p) for p in self.vertices)
        if not vertices or any(len(p) != len(vertices[0]) for p in vertices):
            raise ValueError("A path needs vertices of one common dimension.")
        object.__setattr__(self, "vertices", vertices)

    @property
    def dimension(self):
        return len(self.vertices[0])

    def at(self, position):
        k, ratio = position.segment, position.ratio
        if k >= len(self.vertices) or (ratio and k == len(self.vertices) - 1):
            raise ValueError("Position is outside this path.")
        if not ratio:
            return self.vertices[k]
        return tuple(a + ratio * (b - a)
                     for a, b in zip(self.vertices[k], self.vertices[k + 1]))

    def point(self, index):
        return Subpath(self, PathPosition(index), PathPosition(index))

    def constituents(self):
        """Original word: p0, e01, p1, e12, ..., pm. No merging."""
        result = []
        for k in range(len(self.vertices)):
            if k:
                result.append(Subpath(self, PathPosition(k - 1), PathPosition(k)))
            result.append(self.point(k))
        return tuple(result)


@dataclass(frozen=True)
class Subpath:
    path: Path
    start: PathPosition
    end: PathPosition

    def __post_init__(self):
        self.path.at(self.start)
        self.path.at(self.end)
        if self.start > self.end:
            raise ValueError("A subpath must preserve original progress order.")

    @property
    def is_point(self):
        return self.start == self.end

    def coordinates(self):
        interior = tuple(self.path.vertices[k] for k in range(
            self.start.segment + 1, self.end.segment + 1)
            if PathPosition(k) < self.end)
        return (self.path.at(self.start), *interior, self.path.at(self.end))
