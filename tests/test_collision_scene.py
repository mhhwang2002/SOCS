import pytest

from socs.collision_probe._scene import scene_pairs


def test_explicit_fixture_exclusion_applies_only_to_the_specified_link():
    scene = {
        "robots": [{"links": [{"id": "base"}, {"id": "arm", "parent": "base"}]}],
        "obstacles": [{"id": "pedestal"}, {"id": "sheet"}],
        "excluded_pairs": [("pedestal", "base")],
    }
    _, _, pairs = scene_pairs(scene)
    assert pairs == [("arm", "pedestal"), ("arm", "sheet"), ("base", "sheet")]

    scene["excluded_pairs"] = [("missing link", "pedestal")]
    with pytest.raises(ValueError, match="Invalid excluded collision pair"):
        scene_pairs(scene)
