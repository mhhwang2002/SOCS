"""Exclusive spatial reservations for ordered sweeps."""

from collections.abc import Hashable, Iterable, Mapping
from dataclasses import dataclass
from math import isfinite

from .sweep import Sweep


@dataclass(frozen=True)
class SweepReservation:
    """An approved command and the sweep segments it still holds."""

    command_id: Hashable
    released: int
    remaining: tuple[Sweep, ...]


class SweepReservationManager:
    """Grant requests in call order against current occupancy and active reservations.

    The caller supplies conservative sweeps, including any space needed for
    braking. Progress reports must certify which prefix can be discarded and
    supply the object's actual occupancy. Use unique command IDs per owner
    and deliver reports in order. The manager uses no simulation clock.
    """

    def __init__(self, occupancy: Mapping[Hashable, Sweep], *, tolerance: float = 0):
        if not occupancy:
            raise ValueError("Register at least one object's initial occupancy.")
        if not isfinite(tolerance) or tolerance < 0:
            raise ValueError("Tolerance must be finite and nonnegative.")
        self._dimension = next(iter(occupancy.values())).dimension
        self._tolerance = tolerance
        self._occupancy = dict(occupancy)
        self._active: dict[Hashable, SweepReservation] = {}
        for sweep in self._occupancy.values():
            self._validate_shape(sweep)

    def occupancy(self, owner: Hashable) -> Sweep:
        """Return the latest reported physical occupancy."""
        return self._occupancy[owner]

    def reservation(self, owner: Hashable) -> SweepReservation | None:
        """Return the immutable active reservation, if any."""
        self.occupancy(owner)
        return self._active.get(owner)

    def request(
        self, owner: Hashable, command_id: Hashable, segments: Iterable[Sweep],
    ) -> tuple[Hashable, ...]:
        """Commit a clear request and return an empty tuple, or return its blockers."""
        if self.reservation(owner) is not None:
            raise ValueError("The owner already has an active reservation.")
        pending = tuple(segments)
        if not pending:
            raise ValueError("A request needs at least one sweep segment.")
        for segment in pending:
            self._validate_shape(segment)

        blockers = []
        for other, pose in self._occupancy.items():
            if other == owner:
                continue
            active = self._active.get(other)
            occupied = (pose, *active.remaining) if active is not None else (pose,)
            if any(candidate.intersects(held, self._tolerance)
                   for candidate in pending for held in occupied):
                blockers.append(other)
        if not blockers:
            self._active[owner] = SweepReservation(command_id, 0, pending)
        return tuple(blockers)

    def report_progress(
        self, owner: Hashable, command_id: Hashable, released: int, occupancy: Sweep,
    ) -> None:
        """Report a confirmed cumulative count of released segments and current pose."""
        active = self._matching(owner, command_id)
        total = active.released + len(active.remaining)
        if type(released) is not int or not active.released <= released <= total:
            raise ValueError("Released segment count must advance within the approved command.")
        self._validate_shape(occupancy)
        remaining = active.remaining[released - active.released:]
        self._occupancy[owner] = occupancy
        if remaining:
            self._active[owner] = SweepReservation(command_id, released, remaining)
        else:
            del self._active[owner]

    def report_stopped(self, owner: Hashable, command_id: Hashable, occupancy: Sweep) -> None:
        """After confirmed full stop, discard unused motion and retain the stopped pose."""
        active = self._matching(owner, command_id)
        self.report_progress(owner, command_id, active.released + len(active.remaining), occupancy)

    def _matching(self, owner, command_id):
        active = self.reservation(owner)
        if active is None or active.command_id != command_id:
            raise ValueError("Report does not match the owner's active command.")
        return active

    def _validate_shape(self, sweep):
        if sweep.dimension != self._dimension or not sweep.regions:
            raise ValueError("Reservation sweeps must be nonempty and share the scene dimension.")
