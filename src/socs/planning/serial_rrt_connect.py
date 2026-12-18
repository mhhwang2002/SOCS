"""Serial RRT-Connect with sampled joint-space collision checks."""

from functools import partial

from ._joint_edge_planner import _JointEdgePlanner
from .rrt_connect import rrt_connect


class SerialRRTConnect(_JointEdgePlanner):
    """Grow the trees one edge at a time, batching collision samples within each edge."""

    def __init__(self, probe, *, limits, pose_batch_size=1024, step=0.30, edge_resolution=0.025):
        super().__init__(probe, limits=limits, pose_batch_size=pose_batch_size,
                         step=step, edge_resolution=edge_resolution)

    def solve(self, start, goal, *, seed=7, iterations=2500, guides=(), sample_target=None,
              shortcut_path=True, deadline=None):
        """Find a path within the sample limit and optional absolute perf_counter deadline."""
        if not isinstance(iterations, int) or iterations < 1:
            raise ValueError("iterations must be a positive integer.")
        edge_free = partial(self.edge_free, deadline=deadline)
        path = rrt_connect(self._configuration(start), self._configuration(goal), edge_free,
                           limits=self.limits, seed=seed, iterations=iterations, step=self.step,
                           guides=tuple(self._configuration(guide) for guide in guides),
                           sample_target=sample_target, shortcut_path=shortcut_path)
        self._check_deadline(deadline)
        return path
