import numpy as np
import pytest

from socs.spatial.polyhedral_sweep import DIRECTIONS


def test_cuda_swept_bvh_handles_padding_mixed_bounds_and_plane_feasibility():
    cp = pytest.importorskip("cupy")
    if not cp.cuda.is_available():
        pytest.skip("CUDA is unavailable")

    from socs.spatial.cuda_swept_bvh import CudaSweptBVH

    def intervals(points, directions):
        projections = np.asarray(points) @ np.asarray(directions).T
        return np.stack((projections.min(axis=0), projections.max(axis=0)), axis=-1)

    query = CudaSweptBVH()
    diagonal = ((0, 0, 0), (1, 1, 0))
    off_diagonal = ((0.1, 0.8, 0), (0.2, 0.9, 0))
    aabb_direction = DIRECTIONS[:3]
    line_dop = query.build(cp.asarray([[intervals(diagonal, DIRECTIONS)]]))
    line_aabb = query.build(cp.asarray([[intervals(diagonal, aabb_direction)]]))
    distant = intervals(((2, 2, 0), (3, 3, 0)), aabb_direction)
    other = intervals(off_diagonal, aabb_direction)
    padded = query.build(cp.asarray([[distant, distant, other]]))
    assert query.query(line_aabb, padded).intersects
    mixed = query.query(line_dop, padded)
    assert not mixed.intersects and mixed.leaf_pairs == 1
    assert not query.query(padded, line_dop).intersects
    other_dop = query.build(cp.asarray([[intervals(off_diagonal, DIRECTIONS)]]))
    assert not query.query(line_dop, other_dop).intersects
    touching = query.build(cp.asarray([[intervals(((1, 1, 0),), aabb_direction)]]))
    assert query.query(line_dop, touching).intersects
    empty = query.build(cp.empty((0, 1, 3, 2)))
    assert query.query(line_aabb, empty).node_pairs == 0
