"""Pairwise collision detection for snapshots of geometric regions."""

from collections.abc import Hashable, Iterable, Mapping
from itertools import combinations
from math import isfinite
from typing import Generic, TypeVar

from .regions import Region

ObjectId = TypeVar("ObjectId", bound=Hashable)


class CollisionDetector(Generic[ObjectId]):
    """Check registered pairs against their current world-space regions.

    By default all distinct pairs are checked. Exclusions are unordered and
    applied once at construction. Each call checks a single snapshot using
    the supplied regions' intersection methods.
    """

    def __init__(
        self,
        object_ids: Iterable[ObjectId],
        *,
        exclude: Iterable[tuple[ObjectId, ObjectId]] = (),
        tolerance: float = 0.0,
    ):
        self._ids = tuple(object_ids)
        known = set(self._ids)
        if len(known) != len(self._ids):
            raise ValueError("Collision object IDs must be unique.")
        if not isfinite(tolerance) or tolerance < 0:
            raise ValueError("Collision tolerance must be finite and nonnegative.")
        excluded = set()
        for left, right in exclude:
            if left == right or left not in known or right not in known:
                raise ValueError("An excluded pair must name two distinct registered objects.")
            excluded.add(frozenset((left, right)))
        self._pairs = tuple(
            (left, right) for left, right in combinations(self._ids, 2)
            if frozenset((left, right)) not in excluded
        )
        self._tolerance = tolerance

    @property
    def pairs(self) -> tuple[tuple[ObjectId, ObjectId], ...]:
        """Return the cached pairs in registration order."""
        return self._pairs

    def detect(self, regions: Mapping[ObjectId, Region]) -> list[tuple[ObjectId, ObjectId]]:
        """Return intersecting pairs using one region per registered object."""
        for object_id in self._ids:
            if object_id not in regions:
                raise KeyError(f"Missing collision region for {object_id!r}.")
        return [
            (left, right) for left, right in self._pairs
            if regions[left].intersects(regions[right], self._tolerance)
        ]
