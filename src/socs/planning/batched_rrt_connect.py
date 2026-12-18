"""RRT-Connect with batched GPU validation of sampled joint-space edges."""

from functools import partial
from random import Random

from ._joint_edge_planner import _JointEdgePlanner
from .rrt_connect import _Tree, _join, _sample, shortcut


class BatchedRRTConnect(_JointEdgePlanner):
    """Plan in joint space using a collision probe configured with a kinematic model.

    Tree management runs on the CPU. Nearest-neighbor queries can use either
    CPU or Warp; candidate edges share discrete collision queries on CUDA.
    """

    def __init__(self, probe, *, limits, batch_size=32, pose_batch_size=1024,
                 step=0.30, edge_resolution=0.025, batch_connect=True,
                 nearest_backend="cpu", nearest_block_dim=64):
        super().__init__(probe, limits=limits, pose_batch_size=pose_batch_size,
                         step=step, edge_resolution=edge_resolution)
        if not isinstance(batch_size, int) or batch_size < 1:
            raise ValueError("batch_size must be a positive integer.")
        if nearest_backend not in ("cpu", "gpu"):
            raise ValueError(f"Unknown nearest-neighbor backend: {nearest_backend!r}")
        if type(nearest_block_dim) is not int or not 1 <= nearest_block_dim <= 1024:
            raise ValueError("nearest_block_dim must be an integer from 1 to 1024.")

        self.batch_size = batch_size
        self.batch_connect = batch_connect
        self.nearest_backend = nearest_backend
        self.nearest_block_dim = nearest_block_dim

    def _make_tree(self, root):
        if self.nearest_backend == "gpu":
            from ._warp_nearest import WarpNearest

            return _Tree(root, WarpNearest(len(root), str(getattr(self._probe, "device", "cuda:0")),
                                           block_dim=self.nearest_block_dim))
        return _Tree(root)

    def _extend_batch(self, tree, targets, edges_free):
        proposals = tree.propose_batch(targets, self.step)
        candidates = dict.fromkeys((parent, end) for parent, end, _ in proposals)
        verdicts = iter(edges_free(
            (tree.nodes[parent], end) for parent, end in candidates if tree.nodes[parent] != end
        ))
        indices = []
        for parent, end in candidates:
            if tree.nodes[parent] == end:
                indices.append(parent)
            elif next(verdicts):
                indices.append(tree.add(parent, end))
        return tuple(dict.fromkeys(indices))

    def _connect_serial(self, first, second, indices, edge_free):
        for index in indices:
            target = first.nodes[index]
            while True:
                other, connected = second.extend(target, edge_free, self.step)
                if other is None:
                    break
                if connected:
                    return index, other
        return None

    def _connect_batch(self, first, second, indices, edges_free):
        active = indices
        while active:
            proposals = []
            targets = tuple(first.nodes[index] for index in active)
            for index, (parent, end, reached) in zip(active, second.propose_batch(targets, self.step), strict=True):
                if second.nodes[parent] == end:
                    return index, parent
                proposals.append((index, parent, end, reached))

            # All proposals refer to the same tree snapshot. Multiple targets
            # may share an edge, so check and insert each distinct edge once.
            edges = dict.fromkeys((parent, end) for _, parent, end, _ in proposals)
            valid = edges_free((second.nodes[parent], end) for parent, end in edges)
            children = {}
            for (parent, end), is_free in zip(edges, valid, strict=True):
                if is_free:
                    children[parent, end] = second.add(parent, end)

            remaining = []
            for index, parent, end, reached in proposals:
                child = children.get((parent, end))
                if child is None:
                    continue
                if reached:
                    return index, child
                remaining.append(index)
            active = remaining
        return None

    def solve(self, start, goal, *, seed=7, iterations=2500, guides=(), sample_target=None,
              shortcut_path=True, deadline=None):
        """Find a path within the sample limit and optional absolute perf_counter deadline."""
        if not isinstance(iterations, int) or iterations < 1:
            raise ValueError("iterations must be a positive integer.")
        start, goal = self._configuration(start), self._configuration(goal)
        guides = tuple(self._configuration(guide) for guide in guides)
        edges_free = partial(self.edges_free, deadline=deadline)
        edge_free = partial(self.edge_free, deadline=deadline)
        if not all(edges_free(((start, start), (goal, goal)))):
            raise ValueError("The start or goal is in collision.")
        if edge_free(start, goal):
            return start, goal

        rng = Random(seed)
        start_tree, goal_tree = self._make_tree(start), self._make_tree(goal)
        first, second = start_tree, goal_tree
        for offset in range(0, iterations, self.batch_size):
            self._check_deadline(deadline)
            size = min(self.batch_size, iterations - offset)
            targets = tuple(
                self._configuration(_sample(rng, second.nodes[0], self.limits, guides, sample_target))
                for _ in range(size)
            )
            indices = self._extend_batch(first, targets, edges_free)
            connection = (self._connect_batch(first, second, indices, edges_free) if self.batch_connect
                          else self._connect_serial(first, second, indices, edge_free))
            if connection is not None:
                index, other = connection
                path = _join(first, index, second, other, start_tree)
                path = shortcut(path, edge_free) if shortcut_path else path
                self._check_deadline(deadline)
                return path
            first, second = second, first
        raise RuntimeError(f"No path found within {iterations} RRT iterations.")
