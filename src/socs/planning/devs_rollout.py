"""Generate a child state by executing a DEVS command from a parent snapshot."""

from collections.abc import Callable
from copy import deepcopy
from dataclasses import dataclass
from math import isfinite

from socs.devs.Snapshot import SystemSnapshot
from socs.devs.TESEngin import ExecutionType, TESEnginBase
from socs.devs.TESBase import PortValue, TES


@dataclass(frozen=True)
class RolloutResult:
    """Snapshot of the accepted node and the rejected suffix, if one existed."""

    snapshot: SystemSnapshot
    first_collision_time: float | None = None

    @property
    def truncated(self):
        return self.first_collision_time is not None


class DevsRollout:
    """Try a command on a dedicated, paused planning engine.

    Snapshot identities are specific to that engine's model tree. Collision
    checks are read-only and run at samples, event times and the endpoint.
    The engine's entry snapshot is restored after each attempt.
    """

    def __init__(
        self,
        engine: TESEnginBase,
        collides: Callable[[TES, float], bool],
        *,
        sample_interval: float,
        max_events_at_time: int = 10_000,
    ):
        if not isfinite(sample_interval) or sample_interval <= 0:
            raise ValueError("Collision sample interval must be finite and positive.")
        if type(max_events_at_time) is not int or max_events_at_time < 1:
            raise ValueError("Event limit must be a positive integer.")
        self.engine = engine
        self.collides = collides
        self.sample_interval = sample_interval
        self.max_events_at_time = max_events_at_time

    def extend(
        self,
        parent: SystemSnapshot,
        command: PortValue | None,
        end_time: float,
        *,
        target: TES | None = None,
    ) -> RolloutResult | None:
        """Execute to an absolute end time, or replay only the last clear prefix."""
        if not isfinite(end_time) or end_time <= parent.t_now:
            raise ValueError("Rollout end time must be finite and later than its parent.")
        if parent.t_now + self.sample_interval <= parent.t_now:
            raise ValueError("Collision sample interval is below the clock resolution.")
        if command is not None and not isinstance(command, PortValue):
            raise TypeError("Rollout command must be a PortValue or None.")

        entry = self.engine.capture_snapshot()
        if target is None:
            target = self.engine.model
        else:
            node = target
            while node.parent is not None:
                node = node.parent
            if node is not self.engine.model:
                raise ValueError("Rollout target must belong to the planning engine.")
        try:
            last_safe, collision = self._run(parent, target, command, end_time)
            if collision is None:
                return RolloutResult(self.engine.capture_snapshot())
            if last_safe is None or last_safe <= parent.t_now:
                return None

            _, replay_collision = self._run(parent, target, command, last_safe)
            if replay_collision is not None:
                return None
            return RolloutResult(self.engine.capture_snapshot(), collision)
        finally:
            self.engine.restore_snapshot(entry)

    def _run(self, parent, target, command, end_time):
        engine = self.engine
        engine.restore_snapshot(parent)
        start = parent.t_now
        if self.collides(engine.model, start):
            return None, start
        if command is not None:
            engine.XBuffer.append((target, deepcopy(command)))

        last_safe = None
        index = 1
        time = start
        while True:
            self._settle(time)
            if self.collides(engine.model, time):
                return last_safe, time
            last_safe = time
            if time == end_time:
                return time, None

            next_event, kind = engine.pick_next_execution_time_type()
            sample = start + index * self.sample_interval
            if kind is ExecutionType.END and next_event <= min(sample, end_time):
                raise ValueError("Rollout reaches the planning engine's time bound.")
            time = min(sample, end_time, next_event)
            if time == sample:
                index += 1
            engine.model.Delta_x(None, time)
            engine.tNow = time

    def _settle(self, time):
        """Run the event cascade at one logical time before checking occupancy."""
        for _ in range(self.max_events_at_time):
            next_time, kind = self.engine.pick_next_execution_time_type()
            if next_time != time:
                return
            if kind is ExecutionType.END:
                raise ValueError("Rollout reaches the planning engine's time bound.")
            self.engine.execute_one_step()
        if self.engine.pick_next_execution_time_type()[0] == time:
            raise RuntimeError("DEVS event cascade exceeded the rollout event limit.")
