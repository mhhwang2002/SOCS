"""RRT-Connect with batched GPU validation of sampled joint-space edges."""

from itertools import islice
from math import ceil, isfinite
from random import Random

from .rrt_connect import _Tree, _join, _sample, interpolate, shortcut


class BatchedRRTConnect:
    """Plan in joint space using a Warp probe configured with a kinematic model.

    Tree management runs on the CPU. Nearest-neighbor queries can use either
    CPU or Warp; candidate edges share discrete collision queries on CUDA.
    """

    def __init__(self, probe, *, limits, batch_size=32, pose_batch_size=1024,
                 step=0.30, edge_resolution=0.025, accuracy_mode="triangles", batch_connect=True,
                 nearest_backend="cpu", nearest_block_dim=64):
        if not callable(getattr(probe, "check_joint_batch", None)):
            raise TypeError("The collision probe must support joint-angle batches.")
        self.limits = tuple(tuple(pair) for pair in limits)
        if not self.limits or any(not isfinite(lo) or not isfinite(hi) or lo > hi for lo, hi in self.limits):
            raise ValueError("Expected finite, ordered joint limits.")
        model = getattr(probe, "kinematics", None)
        if model is not None and len(model.joint_names) != len(self.limits):
            raise ValueError("Joint limits must match the collision probe's joint count.")
        if not isinstance(batch_size, int) or batch_size < 1:
            raise ValueError("batch_size must be a positive integer.")
        if not isinstance(pose_batch_size, int) or pose_batch_size < 1:
            raise ValueError("pose_batch_size must be a positive integer.")
        if not isfinite(step) or not isfinite(edge_resolution) or min(step, edge_resolution) <= 0:
            raise ValueError("step and edge_resolution must be finite and positive.")
        if accuracy_mode not in ("triangles", "leaf_bounding_volumes"):
            raise ValueError(f"Unknown collision accuracy mode: {accuracy_mode!r}")
        if nearest_backend not in ("cpu", "gpu"):
            raise ValueError(f"Unknown nearest-neighbor backend: {nearest_backend!r}")
        if type(nearest_block_dim) is not int or not 1 <= nearest_block_dim <= 1024:
            raise ValueError("nearest_block_dim must be an integer from 1 to 1024.")

        self._probe = probe
        self.batch_size = batch_size
        self.pose_batch_size = pose_batch_size
        self.step = step
        self.edge_resolution = edge_resolution
        self.accuracy_mode = accuracy_mode
        self.batch_connect = batch_connect
        self.nearest_backend = nearest_backend
        self.nearest_block_dim = nearest_block_dim

    def _make_tree(self, root):
        if self.nearest_backend == "gpu":
            from ._warp_nearest import WarpNearest

            return _Tree(root, WarpNearest(len(root), getattr(self._probe, "device", "cuda:0"),
                                           block_dim=self.nearest_block_dim))
        return _Tree(root)

    def _configuration(self, values):
        pose = tuple(values)
        if len(pose) != len(self.limits) or any(
            not isfinite(value) or not lo <= value <= hi
            for value, (lo, hi) in zip(pose, self.limits, strict=True)
        ):
            raise ValueError("Configuration must have one finite angle within each joint limit.")
        return pose

    def edges_free(self, edges):
        """Return one sampled collision-free verdict per input edge, in order."""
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
                collision_pairs = self._probe.check_joint_batch(
                    [pose for _, pose in pending], accuracy_mode=self.accuracy_mode, stop_mode="first_detection"
                )
                for (index, _), hits in zip(pending, collision_pairs, strict=True):
                    if hits:
                        verdicts[index] = False
        return tuple(verdicts)

    def edge_free(self, start, end):
        return self.edges_free([(start, end)])[0]

    def _extend_batch(self, tree, targets):
        proposals = tree.propose_batch(targets, self.step)
        candidates = dict.fromkeys((parent, end) for parent, end, _ in proposals)
        verdicts = iter(self.edges_free(
            (tree.nodes[parent], end) for parent, end in candidates if tree.nodes[parent] != end
        ))
        indices = []
        for parent, end in candidates:
            if tree.nodes[parent] == end:
                indices.append(parent)
            elif next(verdicts):
                indices.append(tree.add(parent, end))
        return tuple(dict.fromkeys(indices))

    def _connect_serial(self, first, second, indices):
        for index in indices:
            target = first.nodes[index]
            while True:
                other, connected = second.extend(target, self.edge_free, self.step)
                if other is None:
                    break
                if connected:
                    return index, other
        return None

    def _connect_batch(self, first, second, indices):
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
            valid = self.edges_free((second.nodes[parent], end) for parent, end in edges)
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
              shortcut_path=True):
        """Find a path; iterations bounds the number of sampled extension targets."""
        if not isinstance(iterations, int) or iterations < 1:
            raise ValueError("iterations must be a positive integer.")
        start, goal = self._configuration(start), self._configuration(goal)
        guides = tuple(self._configuration(guide) for guide in guides)
        if not all(self.edges_free(((start, start), (goal, goal)))):
            raise ValueError("The start or goal is in collision.")
        if self.edge_free(start, goal):
            return start, goal

        rng = Random(seed)
        start_tree, goal_tree = self._make_tree(start), self._make_tree(goal)
        first, second = start_tree, goal_tree
        for offset in range(0, iterations, self.batch_size):
            size = min(self.batch_size, iterations - offset)
            targets = tuple(
                self._configuration(_sample(rng, second.nodes[0], self.limits, guides, sample_target))
                for _ in range(size)
            )
            indices = self._extend_batch(first, targets)
            connect = self._connect_batch if self.batch_connect else self._connect_serial
            connection = connect(first, second, indices)
            if connection is not None:
                index, other = connection
                path = _join(first, index, second, other, start_tree)
                return shortcut(path, self.edge_free) if shortcut_path else path
            first, second = second, first
        raise RuntimeError(f"No path found within {iterations} RRT iterations.")
