"""Shared sampled edge validation for joint-space planners."""

from itertools import islice
from math import ceil, isfinite
from time import perf_counter

from .rrt_connect import interpolate


class _JointEdgePlanner:
    def __init__(self, probe, *, limits, pose_batch_size, step, edge_resolution):
        if not callable(getattr(probe, "check_joint_batch", None)):
            raise TypeError("The collision probe must support joint-angle batches.")
        self.limits = tuple(tuple(pair) for pair in limits)
        if not self.limits or any(not isfinite(lo) or not isfinite(hi) or lo > hi for lo, hi in self.limits):
            raise ValueError("Expected finite, ordered joint limits.")
        model = getattr(probe, "kinematics", None)
        if model is not None and len(model.joint_names) != len(self.limits):
            raise ValueError("Joint limits must match the collision probe's joint count.")
        if not isinstance(pose_batch_size, int) or pose_batch_size < 1:
            raise ValueError("pose_batch_size must be a positive integer.")
        if not isfinite(step) or not isfinite(edge_resolution) or min(step, edge_resolution) <= 0:
            raise ValueError("step and edge_resolution must be finite and positive.")
        self._probe = probe
        self.pose_batch_size = pose_batch_size
        self.step = step
        self.edge_resolution = edge_resolution

    def _configuration(self, values):
        pose = tuple(values)
        if len(pose) != len(self.limits) or any(
            not isfinite(value) or not lo <= value <= hi
            for value, (lo, hi) in zip(pose, self.limits, strict=True)
        ):
            raise ValueError("Configuration must have one finite angle within each joint limit.")
        return pose

    def edges_free(self, edges, *, deadline=None):
        """Return verdicts in order, with optional timeout checks between batches."""
        self._check_deadline(deadline)
        edges = [(self._configuration(start), self._configuration(end)) for start, end in edges]
        verdicts = [True] * len(edges)

        def samples():
            for index, (start, end) in enumerate(edges):
                distance = max(abs(b - a) for a, b in zip(start, end, strict=True))
                segments = ceil(distance / self.edge_resolution)
                yield index, start
                for segment in range(1, segments):
                    yield index, interpolate(start, end, segment / segments)
                if segments:
                    yield index, end

        stream = samples()
        while chunk := list(islice(stream, self.pose_batch_size)):
            pending = [(index, pose) for index, pose in chunk if verdicts[index]]
            if pending:
                self._check_deadline(deadline)
                collision_pairs = self._probe.check_joint_batch(
                    [pose for _, pose in pending]
                )
                self._check_deadline(deadline)
                for (index, _), hits in zip(pending, collision_pairs, strict=True):
                    if hits:
                        verdicts[index] = False
        return tuple(verdicts)

    @staticmethod
    def _check_deadline(deadline):
        if deadline is not None and perf_counter() >= deadline:
            raise TimeoutError("RRT-Connect planning deadline reached.")

    def edge_free(self, start, end, *, deadline=None):
        return self.edges_free([(start, end)], deadline=deadline)[0]
