"""SOCS CUDA collision queries against local mesh BVHs."""

from dataclasses import dataclass
from pathlib import Path

import cupy as cp
import numpy as np

from socs.spatial.polyhedral_sweep import DIRECTIONS

from . import BVH_BOUNDS
from ._cuda_fk import launch_fk, prepare_fk
from ._mesh_bvh import build_trees
from ._scene import check_transforms, scene_pairs


@dataclass(frozen=True)
class CudaDevice:
    index: int
    name: str

    def __str__(self):
        return f"cuda:{self.index}"


class CudaCollisionProbe:
    """Reuse local BVHs for batched triangle queries on a CUDA device."""

    def __init__(self, scene, *, device="cuda:0", kinematics=None, fk_block_dim=256,
                 collision_block_dim=256, bvh_bounds="aabb"):
        if bvh_bounds not in BVH_BOUNDS:
            raise ValueError(f"Unknown BVH bounds {bvh_bounds!r}. Expected one of {BVH_BOUNDS}.")
        for name, value in (("fk_block_dim", fk_block_dim), ("collision_block_dim", collision_block_dim)):
            if type(value) is not int or not 1 <= value <= 1024:
                raise ValueError(f"{name} must be an integer from 1 to 1024.")
        label = str(device)
        if not label.startswith("cuda:") or not label[5:].isdigit():
            raise ValueError("Expected a CUDA device such as 'cuda:0'.")
        self._context = cp.cuda.Device(int(label[5:]))
        props = cp.cuda.runtime.getDeviceProperties(self._context.id)
        self.device = CudaDevice(self._context.id, props["name"].decode())
        self.bvh_bounds = bvh_bounds
        self.fk_block_dim = fk_block_dim
        self.collision_block_dim = collision_block_dim
        self.kinematics = kinematics

        links, obstacles, self._pairs = scene_pairs(scene)
        self._link_ids = {item["id"] for item in links}
        if kinematics is not None and (missing := self._link_ids - kinematics.indices.keys()):
            raise ValueError(f"Missing kinematic frames for links: {sorted(missing)}")
        items = links + obstacles
        self._indices = {item["id"]: index for index, item in enumerate(items)}
        self._triangles = [self._mesh_points(item) for item in items]
        self._missing_meshes = [item["id"] for item, mesh in zip(items, self._triangles) if mesh is None]
        self._pair_items = np.asarray([
            sorted((self._indices[a], self._indices[b]),
                   key=lambda i: 0 if self._triangles[i] is None else len(self._triangles[i]))
            for a, b in self._pairs
        ], dtype=np.int32).reshape(-1, 2)
        self._rotations = np.tile(np.eye(3), (len(items), 1, 1))
        self._origins = np.zeros((len(items), 3))
        for item in obstacles:
            if "transform" in item:
                index = self._indices[item["id"]]
                self._rotations[index] = np.asarray(item["transform"]["basis"]).T
                self._origins[index] = item["transform"]["origin"]
        self._mesh_inputs = None
        self._fk_inputs = None

    @staticmethod
    def _mesh_points(item):
        triangles = item.get("triangles")
        if triangles is None:
            if "triangle" not in item:
                return None
            triangles = [item["triangle"]]
        mesh = np.asarray(triangles, dtype=np.float32)
        if mesh.ndim != 3 or mesh.shape[1:] != (3, 3) or not len(mesh) or not np.isfinite(mesh).all():
            raise ValueError(f"Invalid triangle mesh for {item['id']!r}.")
        return mesh.reshape(-1, 3)

    def _prepare_meshes(self):
        if self._mesh_inputs is not None:
            return
        offsets = np.cumsum([0, *map(len, self._triangles)])
        sources, targets = self._pair_items.T
        tasks = [(pair, i) for pair, source in enumerate(sources)
                 for i in range(offsets[source], offsets[source + 1], 3)]
        kind = BVH_BOUNDS.index(self.bvh_bounds)
        directions = np.asarray(DIRECTIONS, dtype=np.float32)
        radii, slabs = [], []

        def collect(points, low, high):
            if kind == 2:
                center = (low + high) / 2
                radii.append(np.linalg.norm(points - center, axis=1).max() + 2e-7)
            else:
                projected = points @ directions.T
                slabs.append(np.stack((projected.min(axis=0) - 2e-7, projected.max(axis=0) + 2e-7), axis=-1))

        nodes, roots, aabb, obb = build_trees({i: self._triangles[i] for i in sorted(set(targets))},
                                             offsets, collect_bounds=collect if kind >= 2 else None,
                                             fit_obb=kind == 1)
        bounds = obb if kind == 1 else aabb
        self._module = cp.RawModule(
            code=Path(__file__).with_name("_mesh_bvh.cu").read_text(encoding="utf-8"),
            options=("--fmad=false", f"-DSOCS_BOUND_KIND={kind}"),
        )
        self._task_count = len(tasks)
        self._mesh_inputs = (
            cp.asarray(np.concatenate(self._triangles)), cp.asarray(tasks, dtype=np.int32),
            cp.asarray([roots[i] for i in targets], dtype=np.int32), cp.asarray(nodes, dtype=np.int32),
            cp.asarray([b[0] for b in bounds], dtype=np.float32), cp.asarray([b[1] for b in bounds], dtype=np.float32),
            cp.asarray([b[2].T for b in obb], dtype=np.float32),
            cp.asarray(radii, dtype=np.float32), cp.asarray(directions), cp.asarray(slabs, dtype=np.float32),
        )

        local = np.asarray([(points.min(axis=0), points.max(axis=0)) for points in self._triangles])
        counts = np.asarray([len(self._triangles[i]) // 3 for i in self._pair_items[:, 0]], dtype=np.int32)
        self._source_triangle_counts = counts
        self._max_triangles = int(counts.max())
        offsets = np.empty(len(counts) + 1, dtype=np.int32)
        offsets[0] = 0
        np.cumsum(counts, out=offsets[1:])
        self._task_offsets = cp.asarray(offsets)
        self._local_boxes = cp.asarray(local)
        self._fixed_frames = cp.asarray(self._rotations), cp.asarray(self._origins)
        self._device_pair_items = cp.asarray(self._pair_items)

    def _world_transforms(self, poses):
        rotations = np.repeat(self._rotations[None], len(poses), axis=0)
        origins = np.repeat(self._origins[None], len(poses), axis=0)
        for row, pose in enumerate(poses):
            for name, frame in pose.items():
                index = self._indices[name]
                rotations[row, index] = np.asarray(frame["basis"]).T
                origins[row, index] = frame["origin"]
        return rotations, origins

    def _prepare_transforms(self, poses):
        rotations, origins = self._world_transforms(poses)
        # Identity item-to-frame mapping because supplied frames already include the obstacles.
        return cp.asarray(rotations), cp.asarray(origins), cp.arange(len(self._indices), dtype=cp.int32)

    def _prepare_joint_transforms(self, angles):
        rotations, origins = self._joint_frames(angles)
        return rotations, origins, self._joint_mapping

    @staticmethod
    def _grid(work, threads):
        return ((work + threads - 1) // threads,)

    def _joint_frames(self, angles):
        model = self.kinematics
        if self._fk_inputs is None:
            mapping = [model.indices[name] if name in self._link_ids else -1 for name in self._indices]
            self._fk_inputs = prepare_fk(model)
            self._joint_mapping = cp.asarray(mapping, dtype=np.int32)
        return launch_fk(self._module.get_function("forward_kinematics"),
                         model, self._fk_inputs, angles, self.fk_block_dim)

    def check(self, pose):
        return self.check_batch([pose])[0]

    def check_batch(self, poses):
        if self.kinematics is not None:
            return self.check_joint_batch(poses)
        return self.check_transform_batch(poses)

    def check_transform_batch(self, poses):
        poses = list(poses)
        for pose in poses:
            check_transforms(pose, self._link_ids)
        return self._query(len(poses), lambda: self._prepare_transforms(poses))

    def check_joint_batch(self, joint_angles):
        if self.kinematics is None:
            raise ValueError("Joint batches require a kinematic model.")
        angles = self.kinematics.joint_batch(joint_angles)
        return self._query(len(angles), lambda: self._prepare_joint_transforms(angles))

    def _query(self, count, prepare):
        if self._missing_meshes:
            raise ValueError(f"Triangle queries require meshes for: {sorted(self._missing_meshes)}")
        if not count or not self._pairs:
            return [[] for _ in range(count)]
        with self._context:
            self._prepare_meshes()
            transforms = prepare()
            hits = cp.zeros((count, len(self._pairs)), dtype=np.int32)
            self._launch_collision(count, transforms, hits)
            results = hits.get()
        return [[self._pairs[i] for i in np.flatnonzero(row)] for row in results]

    def _launch_collision(self, count, transforms, hits):
        rotations, origins, mapping = transforms
        items, pairs = len(self._indices), len(self._pairs)
        threads = self.collision_block_dim
        own = cp.empty((count, items, 2, 3), dtype=np.float32)
        self._module.get_function("link_world_bounds")(
            self._grid(count * items, threads), (threads,),
            (self._local_boxes, mapping, rotations, origins, *self._fixed_frames,
             *map(np.int32, (count, items, origins.shape[1])), own),
        )
        capacity = count * pairs
        self._active_pairs = cp.empty(capacity, dtype=np.int32)
        self._active_count = cp.zeros(1, dtype=np.int32)
        self._collect_pairs(count, own, self._active_pairs, self._active_count)
        # Both launches read the queue length on the device. The bounded grid
        # strides over longer queues and never needs to retrieve the count.
        relative = (cp.empty((capacity, 3, 3), dtype=np.float32),
                    cp.empty((capacity, 3), dtype=np.float32))
        self._module.get_function("relative_active_meshes")(
            (min(128, self._grid(capacity, threads)[0]),), (threads,),
            (self._device_pair_items, mapping, rotations, origins, *self._fixed_frames,
             self._active_pairs, self._active_count, np.int32(pairs), np.int32(origins.shape[1]), *relative),
        )
        self._module.get_function("collide_active_pairs")(
            (min(capacity, 128), min(self._grid(self._max_triangles, threads)[0], 8)), (threads,),
            (*self._mesh_inputs, *relative, self._active_pairs, self._active_count,
             self._task_offsets, np.int32(pairs), hits),
        )

    def _collect_pairs(self, count, own, active, active_count):
        threads = self.collision_block_dim
        pairs = len(self._pairs)
        self._module.get_function("flat_aabb_pairs")(
            self._grid(count * pairs, threads), (threads,),
            (own, self._device_pair_items, *map(np.int32, (count, len(self._indices), pairs)),
             active, active_count),
        )
