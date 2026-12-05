import pytest

from examples.RMFS import path_geometry as rmfs_geometry
from socs import path_geometry
from socs.path_geometry import AABB, Path, PathPosition, Subpath, Sweep


@pytest.mark.parametrize("name", ("AABB", "Path", "PathPosition", "Region", "Subpath", "Sweep"))
def test_rmfs_exports_the_shared_types(name):
    assert getattr(rmfs_geometry, name) is getattr(path_geometry, name)


def test_subpath_preserves_interior_vertices_and_interpolates_endpoints():
    path = Path("arm", ((0, 0, 0), (2, 0, 0), (2, 4, 0)))
    assert PathPosition(0, 1) == PathPosition(1)

    part = Subpath(path, PathPosition(0, 0.5), PathPosition(1, 0.5))
    assert part.coordinates() == ((1.0, 0.0, 0.0), (2.0, 0.0, 0.0), (2.0, 2.0, 0.0))


def test_3d_sweep_detects_contact_and_only_expands_with_tolerance():
    occupied = Sweep(3, (AABB((0, 0, 0), (1, 1, 1)),))
    touching = Sweep(3, (AABB((0, 0, 1), (1, 1, 2)),))
    separated = Sweep(3, (AABB((0, 0, 1.25), (1, 1, 2)),))

    assert occupied.intersects(touching)
    assert not occupied.intersects(separated)
    assert occupied.intersects(separated, tolerance=0.25)


def test_sweep_rejects_a_region_with_a_different_dimension():
    with pytest.raises(ValueError, match="Sweep region dimensions must agree"):
        Sweep(3, (AABB((0, 0), (1, 1)),))
