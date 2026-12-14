"""Bidirectional RRT-Connect for joint configurations."""

from math import dist
from random import Random


def interpolate(start, end, fraction):
    return tuple(a + fraction * (b - a) for a, b in zip(start, end, strict=True))


class _Tree:
    def __init__(self, root, nearest_batch=None):
        self.nodes = [root]
        self.parents = [-1]
        self._nearest_batch = nearest_batch

    def nearest(self, targets):
        if len(self.nodes) == 1:
            return (0,) * len(targets)
        if self._nearest_batch is not None:
            return self._nearest_batch(self.nodes, targets)
        return tuple(min(range(len(self.nodes)), key=lambda i: dist(self.nodes[i], target))
                     for target in targets)

    def propose_batch(self, targets, step):
        return (self._steer(index, target, step)
                for index, target in zip(self.nearest(targets), targets, strict=True))

    def propose(self, target, step):
        return self._steer(self.nearest((target,))[0], target, step)

    def _steer(self, index, target, step):
        start = self.nodes[index]
        gap = dist(start, target)
        if gap == 0:
            return index, start, True
        reached = gap <= step
        end = target if reached else interpolate(start, target, step / gap)
        return index, end, reached

    def add(self, parent, end):
        self.nodes.append(end)
        self.parents.append(parent)
        return len(self.nodes) - 1

    def extend(self, target, edge_free, step):
        index, end, reached = self.propose(target, step)
        start = self.nodes[index]
        if reached and start == end:
            return index, reached
        if not edge_free(start, end):
            return None, False
        return self.add(index, end), reached

    def path_to(self, index):
        path = []
        while index != -1:
            path.append(self.nodes[index])
            index = self.parents[index]
        return tuple(reversed(path))


def _sample(rng, other_root, limits, guides, sample_target):
    if rng.random() < 0.12:
        return other_root
    if guides and rng.random() < 0.55:
        return rng.choice(guides)
    target = sample_target(rng) if sample_target is not None else None
    return tuple(rng.uniform(lo, hi) for lo, hi in limits) if target is None else target


def _join(first, index, second, other, start_tree):
    left, right = first.path_to(index), second.path_to(other)
    if first is not start_tree:
        left, right = right, left
    return left + tuple(reversed(right[:-1]))


def rrt_connect(start, goal, edge_free, *, limits, seed=7, iterations=2500, step=0.30,
                guides=(), sample_target=None, shortcut_path=True):
    """Find a joint path using the supplied joint limits and edge validator.

    An optional sample_target(rng) can supply an alternative configuration
    when neither the opposite root nor a guide was sampled. Returning None
    uses uniform sampling within limits. Disable shortcut_path to return the
    first connected path before path shortening.
    """
    if not edge_free(start, start) or not edge_free(goal, goal):
        raise ValueError("The start or goal is in collision.")
    if edge_free(start, goal):
        return start, goal
    rng = Random(seed)
    start_tree, goal_tree = _Tree(start), _Tree(goal)
    first, second = start_tree, goal_tree
    for _ in range(iterations):
        target = _sample(rng, second.nodes[0], limits, guides, sample_target)
        index, _ = first.extend(target, edge_free, step)
        if index is not None:
            target = first.nodes[index]
            while True:
                other, connected = second.extend(target, edge_free, step)
                if other is None:
                    break
                if connected:
                    path = _join(first, index, second, other, start_tree)
                    return shortcut(path, edge_free) if shortcut_path else path
        first, second = second, first
    raise RuntimeError(f"No path found within {iterations} RRT iterations.")


def shortcut(path, edge_free):
    result = [path[0]]
    index = 0
    while index < len(path) - 1:
        following = len(path) - 1
        while following > index + 1 and not edge_free(path[index], path[following]):
            following -= 1
        result.append(path[following])
        index = following
    return tuple(result)
