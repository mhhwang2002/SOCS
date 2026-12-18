"""Approximate the sweep of actual link triangles with an error-bounded tetrahedral mesh."""

from collections.abc import Mapping
from dataclasses import dataclass
from math import prod
from pathlib import Path

import cupy as cp
import numpy as np

from ..collision_probe import _cuda_fk
from .regions import AABB


# A simplicial decomposition of a triangle crossed with the interpolation interval.
_PRISM_TETRAHEDRA = ((0, 1, 2, 5), (0, 1, 4, 5), (0, 3, 4, 5))
_TETRAHEDRON_FACES = ((0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3))


@dataclass(frozen=True)
class LinkMeshSweep:
    vertices: cp.ndarray
    triangles: cp.ndarray
    deviation: np.ndarray

    def tetrahedra(self, segment):
        """Return the three tetrahedra per source triangle for one refined segment."""
        if not 0 <= segment < len(self.deviation):
            raise IndexError("Refined segment is outside the sweep.")
        with self.vertices.device:
            start = self.vertices[segment, self.triangles]
            end = self.vertices[segment+1, self.triangles]
            return cp.concatenate((start, end), axis=1)[:, cp.asarray(_PRISM_TETRAHEDRA)]

    def cell_faces(self, segment):
        """Return the faces of the tetrahedral cells, including shared/internal faces."""
        with self.vertices.device:
            return self.tetrahedra(segment)[:, :, cp.asarray(_TETRAHEDRON_FACES)]


@dataclass(frozen=True)
class MeshSweep:
    path: np.ndarray
    subdivisions: tuple[int, ...]
    links: Mapping[str, LinkMeshSweep]


@dataclass(frozen=True)
class MeshSweepVoxels:
    origin: tuple[float, float, float]
    pitch: float
    shape: tuple[int, int, int]
    bits: cp.ndarray

    def may_intersect(self, other):
        """A disjoint voxel pair certifies separation of the swept surfaces."""
        if (self.origin, self.pitch, self.shape) != (other.origin, other.pitch, other.shape):
            raise ValueError("Both swept surfaces must use the same voxel grid.")
        if self.bits.device.id != other.bits.device.id:
            raise ValueError("Both swept surfaces must be on the same CUDA device.")
        with self.bits.device:
            return bool(cp.any(self.bits & other.bits))


class CudaMeshSweptVolume:
    """Sample link meshes with CUDA FK and bound the error of their linear sweep cells."""

    def __init__(self, kinematics, meshes: Mapping[str, object], *, device=0):
        if not meshes or meshes.keys() - kinematics.indices.keys():
            raise ValueError("Provide triangle meshes keyed by their kinematic frame names.")
        self.device = cp.cuda.Device(device)
        self.kinematics = kinematics
        self._links = {}
        with self.device:
            source = Path(_cuda_fk.__file__).with_name("_mesh_bvh.cu").read_text(encoding="utf-8")
            module = cp.RawModule(code=source, options=("--fmad=false", "-DSOCS_BOUND_KIND=0"))
            self._fk = module.get_function("forward_kinematics")
            self._fk_inputs = _cuda_fk.prepare_fk(kinematics)
            box_source = Path(__file__).with_name("_mesh_sweep_box.cu").read_text(encoding="utf-8")
            self._box_module = cp.RawModule(code=box_source, options=("--fmad=false",))
            for name, mesh in meshes.items():
                triangles = np.asarray(mesh, dtype=np.float64)
                if (triangles.ndim != 3 or triangles.shape[1:] != (3, 3)
                        or not len(triangles) or not np.isfinite(triangles).all()):
                    raise ValueError(f"Expected finite triangles shaped (count, 3, 3) for {name!r}.")
                # Sort the vertex IDs within each face so neighboring swept triangles
                # agree on the diagonal of the quadrilateral swept by their shared edge.
                vertices, indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
                faces = np.sort(indices.reshape(-1, 3), axis=1)
                edges = triangles - np.roll(triangles, 1, axis=1)
                diameter = np.linalg.norm(edges, axis=2).max()
                radius = np.linalg.norm(vertices, axis=1).max()
                frame = kinematics.indices[name]
                cursor = frame
                ancestors = []
                while cursor >= 0:
                    radius += np.linalg.norm(kinematics.offsets[cursor])
                    coord = kinematics.coordinates[cursor]
                    if coord >= 0:
                        ancestors.append(coord)
                    cursor = kinematics.parents[cursor]
                self._links[name] = (frame, cp.asarray(vertices), cp.asarray(faces), radius,
                                     diameter, ancestors)

    def compute(self, path, *, tolerance, max_subsegments=65536):
        """Return a tetrahedral sweep with a per-link, per-segment spatial error bound.

        The tolerance is in the same units as the input mesh and model offsets.
        """
        angles = self.kinematics.joint_batch(path)
        if len(angles) < 2:
            raise ValueError("Provide a path with at least two configurations.")
        if not np.isfinite(tolerance) or tolerance <= 0:
            raise ValueError("tolerance must be finite and positive.")
        if type(max_subsegments) is not int or max_subsegments < len(angles)-1:
            raise ValueError("max_subsegments must accommodate all input segments.")

        deltas = np.diff(angles, axis=0)
        counts = np.ones(len(deltas), dtype=np.int64)
        for _, _, _, radius, diameter, ancestors in self._links.values():
            travel = np.abs(deltas[:, ancestors]).sum(axis=1)
            # Solve a/n² + b/n ≤ tolerance minus the numerical margin.
            margin = 1.e-10 * (1 + radius)
            budget = tolerance - margin
            if budget <= 0:
                raise ValueError("tolerance is below the floating-point margin.")
            a = (radius / 8) * travel**2
            b = (diameter / 4) * travel
            required = (b + np.hypot(b, 2 * np.sqrt(a) * np.sqrt(budget))) / (2 * budget)
            if not np.isfinite(required).all() or np.any(required > max_subsegments):
                raise ValueError("Sweep exceeds max_subsegments for the requested tolerance.")
            counts = np.maximum(counts, np.ceil(required).astype(np.int64))
        if sum(map(int, counts)) > max_subsegments:
            raise ValueError("Sweep exceeds max_subsegments for the requested tolerance.")

        refined = np.concatenate([
            *(start + (np.arange(n) / n)[:, None] * delta
              for start, delta, n in zip(angles[:-1], deltas, counts, strict=True)),
            angles[-1:],
        ])
        with self.device:
            r, p = _cuda_fk.launch_fk(self._fk, self.kinematics, self._fk_inputs, refined, 128)
            links = {}
            refined_deltas = np.diff(refined, axis=0)
            for name, (frame, vertices, faces, radius, diameter, ancestors) in self._links.items():
                travel = np.abs(refined_deltas[:, ancestors]).sum(axis=1)
                deviation = (radius / 8) * travel**2 + (diameter / 4) * travel + 1.e-10 * (1 + radius)
                if np.any(deviation > tolerance * (1 + 1.e-12)):
                    raise ArithmeticError("The refined path does not meet the spatial tolerance.")
                world = vertices @ r[:, frame].transpose(0, 2, 1) + p[:, frame, None, :]
                links[name] = LinkMeshSweep(world, faces, deviation)
        return MeshSweep(refined, tuple(map(int, counts)), links)

    def classify_box(self, sweep, box):
        """Classify a stationary box against the swept link surfaces within the error bound."""
        if not isinstance(box, AABB) or box.dimension != 3:
            raise ValueError("Expected a 3D AABB.")
        low, high = np.asarray(box.lower), np.asarray(box.upper)
        with self.device:
            shape = cp.asarray((low / 2 + high / 2, high / 2 - low / 2))
            flags = cp.zeros(2, dtype=np.int32)
            kernel = self._box_module.get_function("mesh_sweep_box")
            for link in sweep.links.values():
                if link.vertices.device.id != self.device.id:
                    raise ValueError("The sweep must be on the query device.")
                segments, triangles = len(link.deviation), len(link.triangles)
                kernel(((segments * triangles + 127) // 128,), (128,),
                       (link.vertices, link.triangles, cp.asarray(link.deviation),
                        *map(np.int32, (link.vertices.shape[1], triangles, segments)), shape, flags))
            possible, confirmed = flags.get()
        return "hit" if confirmed else "uncertain" if possible else "clear"

    def voxelize(self, sweep, *, origin, pitch, shape):
        """Rasterize conservative swept-surface cells onto a shared world grid."""
        origin, shape = tuple(origin), tuple(shape)
        if len(origin) != 3 or not np.isfinite(origin).all() or not np.isfinite(pitch) or pitch <= 0:
            raise ValueError("Expected a finite grid origin and positive voxel pitch.")
        if len(shape) != 3 or any(type(n) is not int or not 0 < n <= np.iinfo(np.int32).max for n in shape):
            raise ValueError("Expected three positive grid dimensions.")
        with self.device:
            bits = cp.zeros((prod(shape)+31)//32, dtype=np.uint32)
            overflow = cp.zeros(1, dtype=np.int32)
            grid = cp.asarray((*origin, pitch), dtype=np.float64)
            kernel = self._box_module.get_function("mesh_sweep_voxels")
            for link in sweep.links.values():
                if link.vertices.device.id != self.device.id:
                    raise ValueError("The sweep must be on the query device.")
                segments, triangles = len(link.deviation), len(link.triangles)
                kernel(((segments*triangles+127)//128,), (128,),
                       (link.vertices, link.triangles, cp.asarray(link.deviation),
                        *map(np.int32, (link.vertices.shape[1], triangles, segments)),
                        grid, *map(np.int32, shape), bits, overflow))
            if bool(overflow[0]):
                raise ValueError("The voxel grid must contain the entire error-expanded mesh sweep.")
        return MeshSweepVoxels(origin, pitch, shape, bits)
