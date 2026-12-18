"""CUDA construction of conservative swept bounds along joint-space paths."""

from collections.abc import Mapping
from pathlib import Path

import cupy as cp
import numpy as np

from ..collision_probe import _cuda_fk
from .polyhedral_sweep import DIRECTIONS
from .regions import AABB, OBB


SWEEP_BOUNDS = ("aabb", "26-dop")


class CudaSweptVolume:
    """Build per-segment link bounds from local AABBs or OBBs keyed by frame name."""

    def __init__(self, kinematics, boxes: Mapping[str, AABB | OBB], *, bounds="aabb", device=0):
        if bounds not in SWEEP_BOUNDS:
            raise ValueError(f"Expected sweep bounds in {SWEEP_BOUNDS}.")
        if not boxes or boxes.keys() - kinematics.indices.keys():
            raise ValueError("Provide at least one box and a matching kinematic frame for every box.")
        self.kinematics = kinematics
        self.links = tuple(boxes)
        self.bounds = bounds
        self.directions = DIRECTIONS[:3] if bounds == "aabb" else DIRECTIONS
        self.device = cp.cuda.Device(device)
        self._threads = 128

        centers, edges, frames, radii, starts, ancestors = [], [], [], [], [0], []
        for name, box in boxes.items():
            if isinstance(box, AABB) and box.dimension == 3:
                lower, upper = np.asarray(box.lower), np.asarray(box.upper)
                center, half = lower / 2 + upper / 2, upper / 2 - lower / 2
                axes = np.eye(3)
            elif isinstance(box, OBB):
                center, axes, half = np.asarray(box.center), np.asarray(box.axes), np.asarray(box.half_sizes)
            else:
                raise ValueError("Local bounds must be 3D AABBs or OBBs.")
            half_edges = axes * half[:, None]
            radius = np.linalg.norm(np.abs(axes @ center) + half)
            frame = kinematics.indices[name]
            frames.append(frame)
            while frame >= 0:
                radius += np.linalg.norm(kinematics.offsets[frame])
                coordinate = kinematics.coordinates[frame]
                if coordinate >= 0:
                    ancestors.append(coordinate)
                frame = kinematics.parents[frame]
            centers.append(center)
            edges.append(half_edges)
            radii.append(radius)
            starts.append(len(ancestors))

        fk_source = Path(_cuda_fk.__file__).with_name("_mesh_bvh.cu").read_text(encoding="utf-8")
        sweep_source = Path(__file__).with_name("_swept_volume.cu").read_text(encoding="utf-8")
        with self.device:
            module = cp.RawModule(code=fk_source + "\n" + sweep_source,
                                  options=("--fmad=false", "-DSOCS_BOUND_KIND=0"))
            self._fk = module.get_function("forward_kinematics")
            self._project = module.get_function("sweep_project")
            self._segments = module.get_function("sweep_segments")
            self._fk_inputs = _cuda_fk.prepare_fk(kinematics)
            self._box_inputs = (cp.asarray(frames, dtype=np.int32), cp.asarray(centers),
                                cp.asarray(edges), cp.asarray(self.directions))
            self._margin_inputs = (cp.asarray(radii), cp.asarray(starts, dtype=np.int32),
                                   cp.asarray(ancestors, dtype=np.int32))

    def _launch(self, kernel, size, args):
        threads = self._threads
        kernel(((size + threads - 1) // threads,), (threads,), args)

    def compute_curved(self, path, joint_errors):
        """Enclose curves whose joint-space distance to each chord is bounded in L2."""
        errors = np.asarray(joint_errors, dtype=float)
        if errors.shape != (len(path)-1,) or not np.isfinite(errors).all() or (errors < 0).any():
            raise ValueError("Supply a nonnegative error bound per chord.")
        bounds = self.compute(path)
        # Unit projection normals. Each revolute joint displaces a link point
        # by at most radius * |dq|. Bound L1 by sqrt(dof) * L2.
        with self.device:
            padding = (cp.asarray(errors)[:, None, None] * np.sqrt(len(path[0]))
                       * self._margin_inputs[0][None, :, None])
            bounds[..., 0] -= padding
            bounds[..., 1] += padding
        return bounds

    def compute(self, path):
        """Return a CuPy array of [lower, upper] intervals, indexed by segment, link, and direction.

        Supply an ordered array of at least two joint vectors, including both endpoints.
        """
        angles = self.kinematics.joint_batch(path)
        poses, joints = angles.shape
        if poses < 2:
            raise ValueError("The sweep path must contain at least two configurations.")
        links, directions = len(self.links), len(self.directions)
        segments = poses - 1
        with self.device:
            angles = cp.asarray(np.ascontiguousarray(angles))
            r, p = _cuda_fk.launch_fk(self._fk, self.kinematics, self._fk_inputs, angles, self._threads)
            projected = cp.empty((poses, links, directions, 2), dtype=np.float64)
            result = cp.empty((segments, links, directions, 2), dtype=np.float64)
            self._launch(self._project, poses * links * directions,
                         (r, p, *self._box_inputs, *map(np.int32, (poses, p.shape[1], links, directions)),
                          projected))
            self._launch(self._segments, segments * links,
                         (projected, angles, *self._margin_inputs,
                          *map(np.int32, (segments, links, joints, directions)), result))
        return result
