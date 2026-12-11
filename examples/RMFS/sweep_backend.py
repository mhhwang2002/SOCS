"""Batch RMFS sweep intersections using an optional native CUDA library."""

import ctypes
from itertools import islice
from os import environ
from pathlib import Path
from weakref import finalize

from socs.spatial.sweep import any_sweep_intersection


class SweepBackend:
    def __init__(self):
        path = environ.get("SOCS_RMFS_CUDA_LIBRARY")
        self.library = None
        self.batch = None
        self.arena = None
        self.resident_stats = None
        if path:
            try:
                self.library = ctypes.CDLL(str(Path(path).resolve()))
                self.library.rmfs_cuda_error.argtypes = [ctypes.c_int]
                self.library.rmfs_cuda_error.restype = ctypes.c_char_p
                self.library.rmfs_cuda_check_device.argtypes = []
                self.library.rmfs_cuda_check_device.restype = ctypes.c_int
                self.library.rmfs_cuda_intersects.argtypes = [
                    ctypes.POINTER(ctypes.c_double), ctypes.c_size_t, ctypes.c_size_t,
                    ctypes.c_double, ctypes.POINTER(ctypes.c_int),
                ]
                self.library.rmfs_cuda_intersects.restype = ctypes.c_int
            except (OSError, AttributeError) as error:
                raise RuntimeError(f"Cannot load RMFS CUDA library {path!r}: {error}") from error
            self._check(self.library.rmfs_cuda_check_device())
            if environ.get("SOCS_RMFS_CUDA_BATCH") == "1":
                self.batch = self.library.rmfs_cuda_intersects_many
                self.batch.argtypes = [
                    ctypes.POINTER(ctypes.c_double), ctypes.c_size_t,
                    ctypes.POINTER(ctypes.c_size_t), ctypes.c_uint,
                    ctypes.c_double, ctypes.POINTER(ctypes.c_int),
                ]
                self.batch.restype = ctypes.c_int
            if environ.get("SOCS_RMFS_CUDA_RESIDENT") == "1":
                create = self.library.rmfs_cuda_arena_create
                create.argtypes = []
                create.restype = ctypes.c_void_p
                destroy = self.library.rmfs_cuda_arena_destroy
                destroy.argtypes = [ctypes.c_void_p]
                destroy.restype = None
                self.resident_query = self.library.rmfs_cuda_arena_intersects
                self.resident_query.argtypes = [
                    ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_size_t,
                    ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t), ctypes.c_size_t,
                    ctypes.c_uint, ctypes.c_double, ctypes.POINTER(ctypes.c_int),
                ]
                self.resident_query.restype = ctypes.c_int
                self.arena = create()
                if not self.arena:
                    raise MemoryError("Cannot create the CUDA sweep arena.")
                finalize(self, destroy, self.arena)
                self._resident = {}
                self._box_count = 0
                self.resident_stats = dict(uploaded_rectangles=0, reused_rectangles=0,
                                           metadata_words=0, cache_resets=0)

    def intersects_many(self, requests, tolerance):
        if self.arena:
            return self._intersects_resident(requests, tolerance)
        boxes, offsets, indices = [], [], []
        results = [False] * len(requests)
        for index, (candidate, occupied) in enumerate(requests):
            first = candidate.regions
            second = tuple(box for sweep in occupied for box in sweep.regions)
            if first and second:
                offsets.extend((len(boxes) // 4, len(first), len(second)))
                indices.append(index)
                for box in (*first, *second):
                    boxes.extend(box.lower)
                    boxes.extend(box.upper)
        if indices:
            packed = (ctypes.c_double * len(boxes))(*boxes)
            queries = (ctypes.c_size_t * len(offsets))(*offsets)
            hits = (ctypes.c_int * len(indices))()
            self._check(self.batch(packed, len(boxes) // 4, queries, len(indices),
                                   tolerance, hits))
            for i, hit in zip(indices, hits):
                results[i] = bool(hit)
        return results

    def _intersects_resident(self, requests, tolerance):
        # Sweep objects are immutable. Holding the object keeps its identity
        # unique across both reservation changes and snapshot restores.
        stats = self.resident_stats
        if self._box_count >= 65536:
            self._resident.clear()
            self._box_count = 0
            stats["cache_resets"] += 1
        uploaded = []
        first_new = self._box_count

        def encode(sweep):
            key = id(sweep)
            entry = self._resident.get(key)
            if entry is None:
                entry = (sweep, self._box_count, len(sweep.regions))
                self._resident[key] = entry
                self._box_count += entry[2]
                for box in sweep.regions:
                    uploaded.extend(box.lower)
                    uploaded.extend(box.upper)
            else:
                stats["reused_rectangles"] += entry[2]
            return entry[1:]

        results = [False] * len(requests)
        offsets, ranges, indices = [], [], []
        for index, (candidate, occupied) in enumerate(requests):
            if not candidate.regions:
                continue
            others = [sweep for sweep in occupied if sweep.regions]
            if not others:
                continue
            offsets.append(len(ranges))
            indices.append(index)
            ranges.extend(encode(candidate))
            for sweep in others:
                ranges.extend(encode(sweep))
        if indices:
            base = len(offsets) + 1
            metadata = [*(base + offset for offset in offsets), base + len(ranges), *ranges]
            packed = (ctypes.c_double * len(uploaded))(*uploaded) if uploaded else None
            queries = (ctypes.c_size_t * len(metadata))(*metadata)
            hits = (ctypes.c_int * len(indices))()
            count = self._box_count - first_new
            self._check(self.resident_query(self.arena, packed, first_new, count, queries,
                                             len(metadata), len(indices), tolerance, hits))
            stats["uploaded_rectangles"] += count
            stats["metadata_words"] += len(metadata)
            for i, hit in zip(indices, hits):
                results[i] = bool(hit)
        return results

    def _check(self, status):
        if status:
            message = self.library.rmfs_cuda_error(status).decode()
            raise RuntimeError(f"RMFS CUDA error ({status}): {message}")

    def intersects_any(self, candidate, occupied, tolerance):
        """Check the candidate against an iterable of 2D rectangular sweeps."""
        if self.library is None:
            return any_sweep_intersection(((candidate, sweep) for sweep in occupied), tolerance=tolerance)
        if self.arena:
            return self._intersects_resident([(candidate, occupied)], tolerance)[0]
        first = candidate.regions
        if not first:
            return False
        occupied = iter(occupied)
        while batch := tuple(islice(occupied, 64)):
            second = tuple(box for sweep in batch for box in sweep.regions)
            if not second:
                continue
            packed = (ctypes.c_double * (4 * (len(first) + len(second))))(
                *(value for box in (*first, *second) for value in (*box.lower, *box.upper))
            )
            hit = ctypes.c_int()
            self._check(self.library.rmfs_cuda_intersects(
                packed, len(first), len(second), tolerance, ctypes.byref(hit)
            ))
            if hit.value:
                return True
        return False
