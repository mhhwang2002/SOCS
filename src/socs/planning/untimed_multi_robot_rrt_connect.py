"""Untimed RRT-Connect for a compound state of two independently moving robots."""

from contextvars import ContextVar
from functools import lru_cache
from itertools import product
from math import ceil, dist, isfinite
from random import Random

from .batched_rrt_connect import BatchedRRTConnect
from .rrt_connect import interpolate, shortcut


class UntimedMultiRobotRRTConnect(BatchedRRTConnect):
    """Check both-robot and single-robot proposals with 26-DOP swept volumes."""

    def __init__(self, probe, *, limits, robot_coordinates, sweepers, svh, connect_steps=64,
                 batch_size=32, pose_batch_size=1024, step=0.30, edge_resolution=0.025,
                 nearest_backend="cpu", nearest_block_dim=64, sweep_resolution=None):
        super().__init__(probe, limits=limits, batch_size=batch_size, pose_batch_size=pose_batch_size,
                         step=step, edge_resolution=edge_resolution, nearest_backend=nearest_backend,
                         nearest_block_dim=nearest_block_dim)
        self.robot_coordinates = tuple(map(tuple, robot_coordinates))
        coordinates = self.robot_coordinates
        if (len(coordinates) != 2 or not all(coordinates)
                or sorted((*coordinates[0], *coordinates[1])) != list(range(len(self.limits)))):
            raise ValueError("Two nonempty robot coordinate groups must partition the compound state.")
        self._sweepers = tuple(sweepers)
        if len(self._sweepers) != 2 or any(sweeper.bounds != "26-dop" for sweeper in self._sweepers):
            raise ValueError("Each robot needs a 26-DOP sweeper.")
        if type(connect_steps) is not int or connect_steps < 1:
            raise ValueError("connect_steps must be a positive integer.")
        self.connect_steps = connect_steps
        if sweep_resolution is not None and (not isfinite(sweep_resolution) or sweep_resolution <= 0):
            raise ValueError("sweep_resolution must be finite and positive.")
        self.sweep_resolution = sweep_resolution
        self._svh = svh
        self._fixed_tree = lru_cache(maxsize=32)(self._build_svh)
        self._preference = ContextVar("untimed_move_preference", default=None)

        ownership = [0] * len(self.limits)
        for coordinate in coordinates[1]:
            ownership[coordinate] = 1
        self._ownership = tuple(ownership)

    @classmethod
    def from_scene(cls, scene, *, kinematics, limits, device="cuda:0", **options):
        """Create the CUDA static/self probe and the per-robot SVH inputs."""
        import numpy as np

        from ..collision_probe import CudaCollisionProbe
        from ..collision_probe.kinematics import KinematicModel
        from ..spatial.cuda_swept_bvh import CudaSweptBVH
        from ..spatial.cuda_swept_volume import CudaSweptVolume
        from ..spatial.regions import AABB

        robots = tuple(scene["robots"])
        if len(robots) != 2 or any(not robot["links"] for robot in robots):
            raise ValueError("Untimed planning requires exactly two robots with collision links.")
        device_index = int(device.removeprefix("cuda:")) if device.startswith("cuda:") else None
        if device_index is None or device_index < 0:
            raise ValueError("Expected a CUDA device such as 'cuda:0'.")

        joint_indices = {name: i for i, name in enumerate(kinematics.joint_names)}
        coordinates, sweep_inputs, link_ids = [], [], []
        for robot in robots:
            ancestors = set()
            boxes = {}
            for link in robot["links"]:
                name = link["id"]
                points = CudaCollisionProbe._mesh_points(link)
                if points is None:
                    raise ValueError(f"Swept-volume planning requires a mesh for {name!r}.")
                boxes[name] = AABB(np.min(points, axis=0), np.max(points, axis=0))
                frame = kinematics.indices[name]
                while frame >= 0 and frame not in ancestors:
                    ancestors.add(frame)
                    frame = int(kinematics.parents[frame])
            model = KinematicModel(kinematics.frames[i] for i in sorted(ancestors))
            coordinates.append(tuple(joint_indices[name] for name in model.joint_names))
            sweep_inputs.append((model, boxes))
            link_ids.append(tuple(boxes))

        # Cross-robot decisions are made on the two whole-robot SVHs.
        excluded = tuple(scene.get("excluded_pairs", ()))
        cross_pairs = tuple(product(*link_ids))
        cross_keys = {frozenset(pair) for pair in cross_pairs}
        if any(frozenset(pair) in cross_keys for pair in excluded):
            raise ValueError("The whole-robot SVH test does not support inter-robot pair exclusions.")
        static_scene = dict(scene, excluded_pairs=(*excluded, *cross_pairs))
        probe = CudaCollisionProbe(static_scene, kinematics=kinematics, device=device)
        sweepers = [CudaSweptVolume(model, boxes, bounds="26-dop", device=device_index)
                    for model, boxes in sweep_inputs]
        return cls(probe, limits=limits, robot_coordinates=coordinates, sweepers=sweepers,
                   svh=CudaSweptBVH(device=device_index), **options)

    def _build_svh(self, robot, start, end):
        path = (start, end)
        if self.sweep_resolution is not None:
            travel = max(abs(a-b) for a, b in zip(start, end, strict=True))
            count = max(1, ceil(travel / self.sweep_resolution))
            path = (start, *(interpolate(start, end, i/count) for i in range(1, count)), end)
        return self._svh.build(self._sweepers[robot].compute(path))

    def _robot_pose(self, robot, state):
        return tuple(state[j] for j in self.robot_coordinates[robot])

    def endpoint_pattern(self, start, goal, *, deadline=None):
        """Return (A start, A goal, B start, B goal) vs. the other nominal sweep."""
        start, goal = self._configuration(start), self._configuration(goal)
        sweeps = []
        for robot in range(2):
            self._check_deadline(deadline)
            sweeps.append(self._build_svh(robot, self._robot_pose(robot, start),
                                          self._robot_pose(robot, goal)))
        bits = []
        for robot in range(2):
            for state in (start, goal):
                self._check_deadline(deadline)
                pose = self._robot_pose(robot, state)
                bits.append(int(self._svh.query(self._fixed_tree(robot, pose, pose),
                                                sweeps[1-robot]).intersects))
        self._check_deadline(deadline)
        return tuple(bits)

    def solve(self, start, goal, *, seed=7, iterations=2500, guides=(), sample_target=None,
              shortcut_path=True, deadline=None, pattern_bias=False):
        """Find a path, optionally using nominal endpoint interference as a search hint."""
        options = dict(seed=seed, iterations=iterations, guides=guides, sample_target=sample_target,
                       shortcut_path=shortcut_path, deadline=deadline)
        if not pattern_bias:
            return super().solve(start, goal, **options)
        if not isinstance(iterations, int) or iterations < 1:
            raise ValueError("iterations must be a positive integer.")
        start, goal = self._configuration(start), self._configuration(goal)
        bits = self.endpoint_pattern(start, goal, deadline=deadline)
        a_start, a_goal, b_start, b_goal = bits
        order_a = not b_start and not a_goal
        order_b = not a_start and not b_goal
        preferred = 0 if order_a and not order_b else 1 if order_b and not order_a else None

        def mixed(first, second):
            return tuple(first[i] if robot == 0 else second[i] for i, robot in enumerate(self._ownership))

        if order_a or order_b:
            targets = tuple(q for enabled, q in ((order_a, mixed(goal, start)),
                                                   (order_b, mixed(start, goal))) if enabled)
            options["guides"] = (*guides, *targets)
        if a_goal and b_goal:
            budget = min(32, iterations // 4)
            suggestions, detour, tried = self._parking_candidates(
                start, goal, Random(seed), budget, deadline
            )
            if detour is not None:
                return shortcut(detour, lambda a, b: self.edge_free(a, b, deadline=deadline)) if shortcut_path else detour
            options["iterations"] -= tried
            options["guides"] = (*guides, *suggestions)
        token = self._preference.set((start, preferred))
        try:
            return super().solve(start, goal, **options)
        finally:
            self._preference.reset(token)

    def _parking_candidates(self, start, goal, rng, budget, deadline, robots=(0, 1)):
        """Try general joint perturbations and retain reachable clearance targets."""
        suggestions = []
        for path, tried in self._parking_paths(start, goal, rng, budget, deadline, robots, suggestions):
            return suggestions, path, tried
        return suggestions, None, budget

    def _parking_paths(self, start, goal, rng, budget, deadline, robots, suggestions, *, direct=False):
        """Stream validated detours so a deadline preserves earlier successes."""
        for attempt in range(budget):
            self._check_deadline(deadline)
            robot = robots[attempt % len(robots)]
            turn = attempt // len(robots)
            coordinates = self.robot_coordinates[robot]
            if turn < 2*len(coordinates):
                j = coordinates[turn//2]
                offsets = {j: (.55 if turn % 2 == 0 else -.55)}
            else:
                count = min(2, len(coordinates))
                offsets = {j: rng.uniform(-.9, .9) for j in rng.sample(coordinates, count)}
            parked_start, parked_goal = list(start), list(goal)
            for j, delta in offsets.items():
                lo, hi = self.limits[j]
                parked_start[j] = min(hi, max(lo, start[j]+delta))
                parked_goal[j] = min(hi, max(lo, goal[j]+delta))
            # Keep the other robot at its start while the selected robot yields.
            for j in self.robot_coordinates[1-robot]:
                parked_goal[j] = start[j]
            parked_start, parked_goal = tuple(parked_start), tuple(parked_goal)
            restored_other = tuple(parked_goal[j] if owner == robot else goal[j]
                                   for j, owner in enumerate(self._ownership))
            # Keep reachable RRT guides even when the nominal passage is blocked.
            reachable = None
            if len(suggestions) < 4 and parked_start != start:
                reachable = self.edge_free(start, parked_start, deadline=deadline)
                if reachable:
                    suggestions.append(parked_start)
            if direct:
                if parked_goal == start or restored_other in (parked_goal, goal):
                    continue
                if not all(self.edges_free(((parked_goal, restored_other), (restored_other, goal)),
                                           deadline=deadline)):
                    continue
                if self.edge_free(start, parked_goal, deadline=deadline):
                    yield (start, parked_goal, restored_other, goal), attempt + 1
                    continue
            if parked_start == start or reachable is False:
                continue
            if reachable is None and not self.edge_free(start, parked_start, deadline=deadline):
                continue
            stages = (start, parked_start, parked_goal, restored_other, goal)
            path = (start, *(b for a,b in zip(stages, stages[1:]) if a != b))
            remaining = ((parked_start, parked_goal),) if direct else zip(path[1:-1], path[2:])
            if all(self.edges_free(remaining, deadline=deadline)):
                yield path, attempt + 1

    def edges_free(self, edges, *, deadline=None):
        """Check sampled self/static pairs, then the two swept volumes of each free edge."""
        edges = [(tuple(start), tuple(end)) for start, end in edges]
        static_free = super().edges_free(edges, deadline=deadline)
        result = []
        for (start, end), free in zip(edges, static_free, strict=True):
            if free:
                trees = []
                for i, coordinates in enumerate(self.robot_coordinates):
                    self._check_deadline(deadline)
                    left = tuple(start[j] for j in coordinates)
                    right = tuple(end[j] for j in coordinates)
                    build = self._fixed_tree if left == right else self._build_svh
                    trees.append(build(i, left, right))
                self._check_deadline(deadline)
                free = not self._svh.query(*trees).intersects
                self._check_deadline(deadline)
            result.append(free)
        return tuple(result)

    def _proposals(self, start, target, preferred=None):
        distance = dist(start, target)
        candidates = {}
        for movers in ((0, 1), (0,), (1,)):
            masked = tuple(b if owner in movers else a
                           for a, b, owner in zip(start, target, self._ownership, strict=True))
            gap = dist(start, masked)
            if gap == 0:
                continue
            end = masked if gap <= self.step else interpolate(start, masked, self.step / gap)
            remaining = dist(end, target)
            if remaining < distance and end != start:
                penalty = .20 * self.step if preferred is not None and preferred not in movers else 0.
                candidates.setdefault(end, remaining + penalty)
        return tuple(sorted(candidates, key=candidates.__getitem__))

    def _extend_choices(self, tree, targets, edges_free):
        parents = tree.nearest(targets)
        preference = self._preference.get()
        preferred = None
        if preference is not None:
            start, preferred = preference
            if preferred is not None and tree.nodes[0] != start:
                preferred = 1-preferred
        proposals = [self._proposals(tree.nodes[p], target, preferred) for p,target in zip(parents,targets,strict=True)]
        edges = dict.fromkeys((p, end) for p, choices in zip(parents, proposals, strict=True) for end in choices)
        valid = dict(zip(edges, edges_free((tree.nodes[p], end) for p, end in edges), strict=True))
        added = {}
        nodes = []
        for p, target, choices in zip(parents, targets, proposals, strict=True):
            node = p if tree.nodes[p] == target else None
            for end in choices:
                edge = p, end
                if valid[edge]:
                    if edge not in added:
                        added[edge] = tree.add(p, end)
                    node = added[edge]
                    break
            nodes.append(node)
        return tuple(nodes)

    def _extend_batch(self, tree, targets, edges_free):
        return tuple(dict.fromkeys(node for node in self._extend_choices(tree, targets, edges_free)
                                   if node is not None))

    def _connect_batch(self, first, second, indices, edges_free):
        for _ in range(self.connect_steps):
            if not indices:
                break
            targets = tuple(first.nodes[index] for index in indices)
            reached = self._extend_choices(second, targets, edges_free)
            remaining = []
            for index, target, node in zip(indices, targets, reached, strict=True):
                if node is not None:
                    if second.nodes[node] == target:
                        return index, node
                    remaining.append(index)
            indices = remaining
        return None
