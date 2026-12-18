import pytest

from socs.collision_probe import BVH_BOUNDS, create_collision_probe


@pytest.mark.parametrize("bounds", BVH_BOUNDS)
def test_cuda_bounds_return_all_collision_pairs(bounds):
    cp = pytest.importorskip("cupy")
    if not cp.cuda.is_available():
        pytest.skip("CUDA is unavailable")

    triangle = ((0, 0, 0), (1, 0, 0), (0, 1, 0))
    scene = {
        "robots": [{"links": [{"id": "link", "triangle": triangle}]}],
        "obstacles": [{"id": name, "triangle": triangle} for name in ("b", "a")],
    }
    basis = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    poses = [{"link": {"origin": origin, "basis": basis}} for origin in ((0.1, 0.1, 0), (2, 0, 0))]
    options = {} if bounds == "aabb" else {"bvh_bounds": bounds}
    probe = create_collision_probe(scene, **options)
    assert probe.bvh_bounds == bounds
    assert probe.check_transform_batch(poses) == [[("a", "link"), ("b", "link")], []]
