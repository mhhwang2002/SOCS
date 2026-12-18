"""Warp CUDA collision queries for articulated robots and their environment."""

import numpy as np
import warp as wp
from warp.geometry import intersect_tri_tri

from ._scene import check_transforms, scene_pairs
from ._warp_kinematics import WarpKinematics


@wp.kernel(enable_backward=False)
def intersect_mesh_pairs(
    vertices: wp.array[wp.vec3],
    tasks: wp.array[wp.vec2i],
    target_meshes: wp.array[wp.uint64],
    target_offsets: wp.array[int],
    rotations: wp.array2d[wp.mat33],
    translations: wp.array2d[wp.vec3],
    hits: wp.array2d[int],
):
    pose, task_index = wp.tid()
    task = tasks[task_index]
    pair, vertex = task[0], task[1]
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
            wp.atomic_max(hits, pose, pair, 1)
            break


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

    def _prepare(self, poses):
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
            wp.array(relative_rotation, dtype=wp.mat33, device=self.device),
            wp.array(relative_position, dtype=wp.vec3, device=self.device),
        )

    def _buffers(self, count):
        return wp.empty((count, len(self._pairs)), dtype=wp.int32, device=self.device)

    def _launch(self, transforms, hits):
        hits.zero_()
        dim = (hits.shape[0], len(self._mesh_inputs[1]))
        wp.launch(intersect_mesh_pairs, dim,
                  inputs=[*self._mesh_inputs, *transforms, hits],
                  block_dim=self.collision_block_dim, device=self.device)

    def check(self, pose):
        """Check one joint vector with GPU FK, or one transform map without a model."""
        return self.check_batch([pose])[0]

    def check_batch(self, poses):
        """Run GPU FK on joint batches when a kinematic model is configured."""
        if self._warp_fk is not None:
            return self.check_joint_batch(poses)
        return self.check_transform_batch(poses)

    def check_transform_batch(self, poses):
        """Explicitly use precomputed world transforms for each pose."""
        poses = list(poses)
        for pose in poses:
            check_transforms(pose, self._link_ids)
        return self._query(len(poses), lambda: self._prepare(poses))

    def check_joint_batch(self, joint_angles):
        """Check an (N, D) array of radians in kinematics.joint_names order."""
        if self._warp_fk is None:
            raise ValueError("Joint batches require a kinematic model when creating the CUDA probe.")
        angles = self.kinematics.joint_batch(joint_angles)
        return self._query(
            len(angles),
            lambda: self._warp_fk.relative_transforms(angles, self._gpu_pair_items),
        )

    def _query(self, count, prepare):
        if self._missing_meshes:
            raise ValueError(f"Triangle mode requires meshes for: {sorted(self._missing_meshes)}")
        if not count or not self._pairs:
            return [[] for _ in range(count)]
        self._prepare_meshes()

        transforms = prepare()
        hits = self._buffers(count)
        self._launch(transforms, hits)
        return [[self._pairs[index] for index in np.flatnonzero(row)] for row in hits.numpy()]
