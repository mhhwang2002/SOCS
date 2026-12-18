"""Build and query CUDA BVHs over AABB or 26-DOP swept parts."""

from dataclasses import dataclass
from itertools import combinations
from pathlib import Path

import cupy as cp
import numpy as np

from .polyhedral_sweep import DIRECTIONS


@dataclass(frozen=True)
class SweptBVH:
    parts: cp.ndarray
    boxes: cp.ndarray | None
    order: cp.ndarray | None
    leaf_base: int


@dataclass(frozen=True)
class SweptBVHIntersection:
    intersects: bool
    node_pairs: int
    leaf_pairs: int


class CudaSweptBVH:
    """Compare swept bounds with a GPU wavefront and AABB internal nodes."""

    def __init__(self, *, device=0):
        self.device = cp.cuda.Device(device)
        self._threads = 128
        with self.device:
            source = Path(__file__).with_name("_swept_bvh.cu").read_text(encoding="utf-8")
            self._module = cp.RawModule(code=source, options=("--fmad=false",))
        self._planes = None

    def _launch(self, name, size, args):
        threads = self._threads
        self._module.get_function(name)(((size + threads - 1) // threads,), (threads,), args)

    def _prepare_planes(self):
        if self._planes is None:
            directions = np.asarray(DIRECTIONS)
            normals = np.stack((directions, -directions), axis=1).reshape(-1, 3)
            triples = np.asarray(list(combinations(range(len(normals)), 3)), dtype=np.int32)
            matrices = normals[triples]
            valid = np.abs(np.linalg.det(matrices)) > 1e-12
            triples, matrices = triples[valid], matrices[valid]
            self._planes = (cp.asarray(normals), cp.asarray(triples), cp.asarray(np.linalg.inv(matrices)),
                            np.int32(len(triples)))
        return self._planes

    def build(self, intervals):
        """Build from the interval array returned by CudaSweptVolume.compute()."""
        if intervals.ndim != 4 or intervals.shape[-2:] not in ((3, 2), (13, 2)):
            raise ValueError("Expected swept intervals shaped (segments, links, 3 or 13, 2).")
        with self.device:
            dirs = intervals.shape[-2]
            parts = cp.ascontiguousarray(intervals, dtype=np.float64).reshape(-1, dirs, 2)
            count = len(parts)
            if not count:
                return SweptBVH(parts, None, None, 0)
            centers = cp.ascontiguousarray((parts[:, :3, 0] + parts[:, :3, 1]) * 0.5)
            keys = cp.empty(count, dtype=np.uint64)
            self._launch("sv_morton", count,
                         (centers, centers.min(axis=0), centers.max(axis=0), np.int32(count), keys))
            order = cp.argsort(keys).astype(cp.int64, copy=False)
            base = 1 << (count-1).bit_length()
            boxes = cp.empty((2*base, 3, 2), dtype=np.float64)
            self._launch("sv_leaves", base, (parts, np.int32(dirs), order, np.int32(count), np.int32(base), boxes))
            start = base // 2
            while start:
                self._launch("sv_merge", start, (boxes, np.int32(start)))
                start //= 2
            return SweptBVH(parts, boxes, order, base)

    def query(self, a, b):
        """Return the overlap verdict and the number of visited node and leaf pairs."""
        if a.parts.device.id != self.device.id or b.parts.device.id != self.device.id:
            raise ValueError("Both BVHs must be on the query device.")
        if not a.leaf_base or not b.leaf_base:
            return SweptBVHIntersection(False, 0, 0)
        with self.device:
            return self._query(a, b)

    def _query(self, a, b):
        dirs_a, dirs_b = a.parts.shape[1], b.parts.shape[1]
        # AABB-only queries never read plane data.
        planes = (self._prepare_planes() if 13 in (dirs_a, dirs_b)
                  else (np.uint64(0), np.uint64(0), np.uint64(0), np.int32(0)))
        frontier = cp.asarray([[1, 1]], dtype=np.int32)
        status = cp.zeros(2, dtype=np.int32)
        visits = 0
        while len(frontier):
            size = len(frontier)
            visits += size
            children = cp.empty((2*size, 2), dtype=np.int32)
            counts = cp.empty(size, dtype=np.int32)
            self._launch("sv_visit", size,
                         (frontier, np.int32(size), a.boxes, b.boxes,
                          *map(np.int32, (a.leaf_base, b.leaf_base)), a.order, b.order,
                          a.parts, b.parts, *map(np.int32, (dirs_a, dirs_b)), *planes,
                          children, counts, status))
            ends = cp.cumsum(counts, dtype=np.int32)
            next_size, hit, leaf_pairs = cp.concatenate((ends[-1:], status)).get()
            if hit or not next_size:
                return SweptBVHIntersection(bool(hit), visits, int(leaf_pairs))
            frontier = cp.empty((int(next_size), 2), dtype=np.int32)
            self._launch("sv_scatter", size, (children, counts, ends, np.int32(size), frontier))
