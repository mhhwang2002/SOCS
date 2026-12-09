import pytest

from socs.spatial import (
    AABB, OBB, CollisionDetector, Path, PathPosition, Subpath, Sweep, SweepReservationManager,
)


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


def test_collision_detector_reuses_pairs_across_position_changes():
    detector = CollisionDetector(("pallet", "fork", "wall"), exclude=[("fork", "pallet")])
    pallet = AABB((0, 0, 0), (1, 1, 1))
    wall = AABB((3, 0, 0), (4, 1, 1))
    axes = ((1, 0, 0), (0, 1, 0), (0, 0, 1))

    def snapshot(x):
        return {"pallet": pallet, "wall": wall, "fork": OBB((x, .5, .5), axes, (.5, .5, .5))}

    assert detector.pairs == (("pallet", "wall"), ("fork", "wall"))
    assert detector.detect(snapshot(.5)) == []
    assert detector.detect(snapshot(2.5)) == [("fork", "wall")]
    assert detector.detect(snapshot(.5)) == []


def test_collision_detector_reports_missing_region_even_when_pair_is_excluded():
    detector = CollisionDetector(("a", "b"), exclude=[("a", "b")])
    with pytest.raises(KeyError, match="Missing collision region for 'b'"):
        detector.detect({"a": AABB((0, 0), (1, 1))})


def test_sweep_reservation_releases_only_confirmed_prefix_and_keeps_stopped_occupancy():
    axes = ((1, 0, 0), (0, 1, 0), (0, 0, 1))

    def space(x, half_width=.25):
        return Sweep(3, (OBB((x, 0, 0), axes, (half_width, .25, .25)),))

    reservations = SweepReservationManager({"A": space(0), "B": space(8)})
    entry, exit_ = space(1, 1), space(3, 1)
    assert reservations.request("A", "move A", (entry, exit_)) == ()
    assert reservations.request("B", "move B", (space(1),)) == ("A",)
    assert reservations.reservation("B") is None
    with pytest.raises(ValueError, match="active command"):
        reservations.report_progress("A", "wrong ID", 1, space(3))
    assert reservations.reservation("A").remaining == (entry, exit_)

    reservations.report_progress("A", "move A", 1, space(3))
    assert reservations.reservation("A").remaining == (exit_,)
    with pytest.raises(ValueError, match="segment count"):
        reservations.report_progress("A", "move A", 0, space(1))
    assert reservations.request("B", "move B", (space(1),)) == ()
    reservations.report_progress("B", "move B", 1, space(1))

    reservations.report_stopped("A", "move A", space(3))
    assert reservations.reservation("A") is None
    assert reservations.request("B", "retry B", (space(3),)) == ("A",)
    assert reservations.request("B", "retry B", (space(3.8),)) == ()
