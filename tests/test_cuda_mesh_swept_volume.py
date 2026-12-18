import numpy as np
import pytest

from socs.spatial import AABB

def test_mesh_sweep_refines_rotation_and_bounds_interpolated_cells():
    cp = pytest.importorskip("cupy")
    if not cp.cuda.is_available():
        pytest.skip("CUDA is unavailable")

    from socs.collision_probe.kinematics import KinematicFrame, KinematicModel
    from socs.spatial.cuda_mesh_swept_volume import CudaMeshSweptVolume

    model = KinematicModel((KinematicFrame("joint", None, axis=(0, 0, 1)),
                            KinematicFrame("link", "joint", (0.6, 0, 0), axis=(0, 1, 0))))
    # Three distinct x coordinates keep the test's local vertex order through vertex deduplication.
    mesh = np.asarray([[(0.1, 0, 0), (0.2, 0.4, 0), (0.9, 0, 0.3)]])
    sweeper = CudaMeshSweptVolume(model, {"link": mesh})
    path = [(0, 0), (1, 0.4), (1, 0.4)]
    loose = sweeper.compute(path, tolerance=0.05)
    fine = sweeper.compute(path, tolerance=0.01)
    assert fine.subdivisions[0] > loose.subdivisions[0] > 1
    assert fine.subdivisions[1] == 1
    link = fine.links["link"]
    assert np.all(link.deviation <= 0.01)
    assert link.cell_faces(0).shape == (1, 3, 4, 3, 3)
    assert link.deviation[-1] < 1e-8
    np.testing.assert_allclose(link.vertices[-1].get(), link.vertices[-2].get(), atol=1e-12)

    weights = np.array((0.1, 0.2, 0.3, 0.4))
    point = weights[:3] @ mesh[0] + weights[3] * mesh[0, 2]
    for i in range(len(link.deviation)):
        q = (1-weights[3]) * fine.path[i] + weights[3] * fine.path[i+1]
        rotations, origins = model.world_frames([q])
        actual = rotations[0, 1] @ point + origins[0, 1]
        approximated = weights @ link.tetrahedra(i).get()[0, 0]
        assert np.linalg.norm(actual - approximated) <= link.deviation[i]

    with pytest.raises(ValueError, match="max_subsegments"):
        sweeper.compute(path, tolerance=0.01, max_subsegments=2)

    stationary = sweeper.compute([(0, 0), (0, 0)], tolerance=0.01)
    assert sweeper.classify_box(stationary, AABB((0.69, -0.01, -0.01), (0.71, 0.01, 0.01))) == "hit"
    assert sweeper.classify_box(stationary, AABB((0.7, 0., 0.), (0.7, 0., 0.))) == "uncertain"
    assert sweeper.classify_box(stationary, AABB((5., 5., 5.), (6., 6., 6.))) == "clear"

    grid = dict(origin=(-2., -2., -2.), shape=(80, 80, 80), pitch=0.05)
    swept_voxels = sweeper.voxelize(fine, **grid)
    assert swept_voxels.may_intersect(sweeper.voxelize(stationary, **grid))
    opposite = sweeper.compute([(np.pi, 0), (np.pi, 0)], tolerance=0.01)
    assert not swept_voxels.may_intersect(sweeper.voxelize(opposite, **grid))
    with pytest.raises(ValueError, match="entire error-expanded"):
        sweeper.voxelize(fine, **{**grid, "shape": (1, 1, 1)})
