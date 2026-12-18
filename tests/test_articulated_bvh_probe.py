import pytest

from socs.collision_probe import ArticulatedBVHCollisionProbe, CudaCollisionProbe
from socs.collision_probe.kinematics import KinematicFrame, KinematicModel


def test_articulated_refit_preserves_own_links_children_and_exclusions():
    cp = pytest.importorskip("cupy")
    if not cp.cuda.is_available():
        pytest.skip("CUDA is unavailable")

    triangle = ((0, 0, 0), (1, 0, 0), (0, 1, 0))
    scene = {
        "robots": [
            {"links": [{"id": "root", "triangle": triangle},
                       {"id": "child", "parent": "root", "triangle": triangle}]},
            {"links": [{"id": "second", "triangle": triangle}]},
        ],
        "obstacles": [{"id": "obstacle", "triangle": triangle}],
        "excluded_pairs": [("root", "second")],
    }
    model = KinematicModel((
        KinematicFrame("root", None, axis=(0, 0, 1)),
        KinematicFrame("child", "root", (3, 0, 0)),
        KinematicFrame("second", None, (3, 0, 0)),
    ))
    # The child reaches the other robot in the first pose. In the second,
    # only the first robot's own root mesh intersects the obstacle.
    angles = ((0.,), (3.141592653589793,))
    expected = [[("child", "second"), ("obstacle", "root")], [("obstacle", "root")]]
    probe = ArticulatedBVHCollisionProbe(scene, kinematics=model)
    assert CudaCollisionProbe(scene, kinematics=model).check_joint_batch(angles) == expected
    assert probe.check_joint_batch(angles) == expected
    assert probe.check_transform_batch(model.transforms(angles, ("root", "child", "second"))) == expected
    assert probe.check_joint_batch(angles[::-1]) == expected[::-1]
    assert probe.check_joint_batch(angles * 50) == expected * 50

    separated = {name: {"origin": (10 * i, 0, 0),
                        "basis": ((1, 0, 0), (0, 1, 0), (0, 0, 1))}
                 for i, name in enumerate(("root", "child", "second"), 1)}
    assert probe.check_transform_batch([separated]) == [[]]
    assert int(probe._active_count.get()[0]) == 0
    assert probe.check_joint_batch(angles) == expected
