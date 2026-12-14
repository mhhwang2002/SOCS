"""Warp CUDA collision queries for articulated robots and their environment."""

import numpy as np
import warp as wp
from warp.geometry import intersect_tri_tri

from ._scene import check_modes, check_transforms, scene_pairs
from ._warp_kinematics import WarpKinematics


@wp.func
def record_hit(hits: wp.array2d[int], first: wp.array[int], pose: int, pair: int, first_only: bool):
    if first_only:
        wp.atomic_min(first, pose, pair)
    else:
        wp.atomic_max(hits, pose, pair, 1)


@wp.kernel(enable_backward=False)
def intersect_mesh_pairs(
    vertices: wp.array[wp.vec3],
    tasks: wp.array[wp.vec2i],
    target_meshes: wp.array[wp.uint64],
    target_offsets: wp.array[int],
    rotations: wp.array2d[wp.mat33],
    translations: wp.array2d[wp.vec3],
    hits: wp.array2d[int],
    first: wp.array[int],
    first_only: bool,
):
    pose, task_index = wp.tid()
    task = tasks[task_index]
    pair, vertex = task[0], task[1]
    if first_only and pair >= wp.atomic_min(first, pose, target_meshes.shape[0]):
        return
    rotation = rotations[pose, pair]
    translation = translations[pose, pair]
    a = rotation @ vertices[vertex] + translation
    b = rotation @ vertices[vertex + 1] + translation
    c = rotation @ vertices[vertex + 2] + translation
    padding = wp.vec3(1.0e-7)
    lower = wp.min(a, wp.min(b, c)) - padding
    upper = wp.max(a, wp.max(b, c)) + padding
    query = wp.mesh_query_aabb(target_meshes[pair], lower, upper)
    face = int(0)
    while wp.mesh_query_next(query, face):
        offset = target_offsets[pair] + 3 * face
        if intersect_tri_tri(
            a, b, c, vertices[offset], vertices[offset + 1], vertices[offset + 2], tol=1.0e-12
        ):
            record_hit(hits, first, pose, pair, first_only)
            break


@wp.func
def separates_boxes(
    axis: wp.vec3d, center_delta: wp.vec3d, rotation: wp.mat33d, source_half: wp.vec3d, target_half: wp.vec3d,
):
    axis_length = wp.length(axis)
    if axis_length < wp.float64(1.0e-12):
        return False
    source_projection = wp.transpose(rotation) @ axis
    source_radius = wp.dot(source_half, wp.abs(source_projection))
    target_radius = wp.dot(target_half, wp.abs(axis))
    return wp.abs(wp.dot(center_delta, axis)) > source_radius + target_radius + wp.float64(1.0e-9) * axis_length


@wp.kernel(enable_backward=False)
def intersect_box_pairs(
    centers: wp.array[wp.vec3d],
    half_sizes: wp.array[wp.vec3d],
    pair_items: wp.array[wp.vec2i],
    rotations: wp.array2d[wp.mat33d],
    translations: wp.array2d[wp.vec3d],
    hits: wp.array2d[int],
    first: wp.array[int],
    first_only: bool,
):
    pose, pair = wp.tid()
    if first_only and pair >= wp.atomic_min(first, pose, pair_items.shape[0]):
        return
    items = pair_items[pair]
    source, target = items[0], items[1]
    rotation = rotations[pose, pair]
    delta = rotation @ centers[source] + translations[pose, pair] - centers[target]
    source_half = half_sizes[source]
    target_half = half_sizes[target]
    for i in range(3):
        target_axis = wp.vec3d()
        target_axis[i] = wp.float64(1.0)
        source_axis = wp.vec3d(rotation[0, i], rotation[1, i], rotation[2, i])
        if separates_boxes(target_axis, delta, rotation, source_half, target_half):
            return
        if separates_boxes(source_axis, delta, rotation, source_half, target_half):
            return
        for j in range(3):
            other_axis = wp.vec3d()
            other_axis[j] = wp.float64(1.0)
            if separates_boxes(wp.cross(source_axis, other_axis), delta, rotation, source_half, target_half):
                return
    record_hit(hits, first, pose, pair, first_only)


class WarpCollisionProbe:
    """Cache a fixed scene on a CUDA device and query one pose or a batch."""

    def __init__(self, scene, *, device="cuda:0", kinematics=None, fk_block_dim=256,
                 collision_block_dim=256):
        for name, value in (("fk_block_dim", fk_block_dim), ("collision_block_dim", collision_block_dim)):
            if type(value) is not int or not 1 <= value <= 1024:
                raise ValueError(f"{name} must be an integer from 1 to 1024.")
        self.device = wp.get_device(device)
        if not self.device.is_cuda:
            raise ValueError("WarpCollisionProbe requires a CUDA device.")
        self.collision_block_dim = collision_block_dim
        links, obstacles, self._pairs = scene_pairs(scene)
        self._link_ids = {link["id"] for link in links}
        items = links + obstacles
        self._indices = {item["id"]: index for index, item in enumerate(items)}

        centers = np.asarray([item["box"]["center"] for item in items], dtype=float)
        half = np.asarray([item["box"]["half"] for item in items], dtype=float)
        if not items:
            centers = half = np.empty((0, 3))
        if (centers.shape != (len(items), 3) or half.shape != (len(items), 3)
                or not np.isfinite(centers).all() or not np.isfinite(half).all() or (half < 0).any()):
            raise ValueError("Invalid collision bounding box.")
        self._centers = wp.array(centers, dtype=wp.vec3d, device=self.device)
        self._half = wp.array(half, dtype=wp.vec3d, device=self.device)

        self._rotations = np.tile(np.eye(3), (len(items), 1, 1))
        self._origins = np.zeros((len(items), 3))
        for item in obstacles:
            if "transform" in item:
                index = self._indices[item["id"]]
                self._rotations[index] = np.asarray(item["transform"]["basis"]).T
                self._origins[index] = item["transform"]["origin"]

        self._triangles = [self._mesh_points(item) for item in items]
        self._missing_meshes = [item["id"] for item, points in zip(items, self._triangles) if points is None]
        indices = [sorted((self._indices[a], self._indices[b]), key=self._mesh_size) for a, b in self._pairs]
        self._pair_items = np.asarray(indices, dtype=np.int32).reshape(-1, 2)
        self._gpu_pair_items = wp.array(self._pair_items, dtype=wp.vec2i, device=self.device)
        self._mesh_inputs = None
        self.kinematics = kinematics
        self._warp_fk = None if kinematics is None else WarpKinematics(
            kinematics, self._indices, self._link_ids, self._rotations, self._origins, self.device,
            block_dim=fk_block_dim,
        )

    @staticmethod
    def _mesh_points(item):
        triangles = item.get("triangles")
        if triangles is None and "triangle" in item:
            triangles = [item["triangle"]]
        if triangles is None:
            return None
        points = np.asarray(triangles, dtype=np.float32)
        if points.ndim != 3 or points.shape[1:] != (3, 3) or not len(points) or not np.isfinite(points).all():
            raise ValueError(f"Invalid triangle mesh for {item['id']!r}.")
        return points.reshape(-1, 3)

    def _mesh_size(self, index):
        points = self._triangles[index]
        return len(points) if points is not None else 0

    def _prepare_meshes(self):
        if self._mesh_inputs is not None:
            return
        offsets = np.cumsum([0] + [len(points) for points in self._triangles])
        vertices = wp.array(np.concatenate(self._triangles), dtype=wp.vec3, device=self.device)
        self._meshes = []
        for points in self._triangles:
            local = wp.array(points, dtype=wp.vec3, device=self.device)
            indices = wp.array(np.arange(len(points), dtype=np.int32), dtype=wp.int32, device=self.device)
            self._meshes.append(wp.Mesh(local, indices))

        tasks = [(pair, vertex) for pair, (source, _) in enumerate(self._pair_items)
                 for vertex in range(offsets[source], offsets[source + 1], 3)]
        targets = self._pair_items[:, 1]
        self._mesh_inputs = (
            vertices,
            wp.array(tasks, dtype=wp.vec2i, device=self.device),
            wp.array([self._meshes[i].id for i in targets], dtype=wp.uint64, device=self.device),
            wp.array(offsets[targets], dtype=wp.int32, device=self.device),
        )

    def _prepare(self, poses, *, boxes):
        rotations = np.repeat(self._rotations[None], len(poses), axis=0)
        origins = np.repeat(self._origins[None], len(poses), axis=0)
        for row, pose in enumerate(poses):
            for identifier, frame in pose.items():
                index = self._indices[identifier]
                rotations[row, index] = np.asarray(frame["basis"]).T
                origins[row, index] = frame["origin"]
        sources, targets = self._pair_items.T
        inverse = rotations[:, targets].swapaxes(-1, -2)
        relative_rotation = inverse @ rotations[:, sources]
        delta = origins[:, sources] - origins[:, targets]
        relative_position = (inverse @ delta[..., None])[..., 0]
        return (
            wp.array(relative_rotation, dtype=wp.mat33d if boxes else wp.mat33, device=self.device),
            wp.array(relative_position, dtype=wp.vec3d if boxes else wp.vec3, device=self.device),
        )

    def _buffers(self, count):
        hits = wp.empty((count, len(self._pairs)), dtype=wp.int32, device=self.device)
        first = wp.empty(count, dtype=wp.int32, device=self.device)
        return hits, first

    def _launch(self, transforms, buffers, *, boxes, first_only):
        hits, first = buffers
        if first_only:
            first.fill_(len(self._pairs))
        else:
            hits.zero_()
        if boxes:
            kernel = intersect_box_pairs
            dim = hits.shape
            inputs = (self._centers, self._half, self._gpu_pair_items)
        else:
            kernel = intersect_mesh_pairs
            dim = (hits.shape[0], len(self._mesh_inputs[1]))
            inputs = self._mesh_inputs
        wp.launch(kernel, dim, inputs=[*inputs, *transforms, hits, first, first_only],
                  block_dim=self.collision_block_dim, device=self.device)

    def check(self, pose, accuracy_mode="leaf_bounding_volumes", stop_mode="all_detection"):
        """Check one joint vector with GPU FK, or one transform map without a model."""
        return self.check_batch([pose], accuracy_mode, stop_mode)[0]

    def check_batch(self, poses, accuracy_mode="leaf_bounding_volumes", stop_mode="all_detection"):
        """Run GPU FK on joint batches when a kinematic model is configured."""
        if self._warp_fk is not None:
            return self.check_joint_batch(poses, accuracy_mode, stop_mode)
        return self.check_transform_batch(poses, accuracy_mode, stop_mode)

    def check_transform_batch(self, poses, accuracy_mode="leaf_bounding_volumes", stop_mode="all_detection"):
        """Explicitly use precomputed world transforms for each pose."""
        check_modes(accuracy_mode, stop_mode)
        poses = list(poses)
        for pose in poses:
            check_transforms(pose, self._link_ids)
        boxes = accuracy_mode == "leaf_bounding_volumes"
        return self._query(len(poses), boxes, stop_mode, lambda: self._prepare(poses, boxes=boxes))

    def check_joint_batch(self, joint_angles, accuracy_mode="leaf_bounding_volumes", stop_mode="all_detection"):
        """Check an (N, D) array of radians in kinematics.joint_names order."""
        check_modes(accuracy_mode, stop_mode)
        if self._warp_fk is None:
            raise ValueError("Joint batches require a kinematic model when creating the CUDA probe.")
        angles = self.kinematics.joint_batch(joint_angles)
        boxes = accuracy_mode == "leaf_bounding_volumes"
        return self._query(
            len(angles), boxes, stop_mode,
            lambda: self._warp_fk.relative_transforms(angles, self._gpu_pair_items, boxes=boxes),
        )

    def _query(self, count, boxes, stop_mode, prepare):
        if not boxes and self._missing_meshes:
            raise ValueError(f"Triangle mode requires meshes for: {sorted(self._missing_meshes)}")
        if not count or not self._pairs:
            return [[] for _ in range(count)]
        if not boxes:
            self._prepare_meshes()

        first_only = stop_mode == "first_detection"
        transforms = prepare()
        hits, first = self._buffers(count)
        self._launch(transforms, (hits, first), boxes=boxes, first_only=first_only)
        if first_only:
            return [[self._pairs[index]] if index < len(self._pairs) else [] for index in first.numpy()]
        return [[self._pairs[index] for index in np.flatnonzero(row)] for row in hits.numpy()]
