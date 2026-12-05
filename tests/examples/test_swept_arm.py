from math import pi, sqrt

from examples.SingleArmCell.motion import forward_kinematics
from examples.SingleArmCell.swept_arm import segment_sweep, waypoint_sweeps
from examples.SingleArmCell.trajectory import JointTrajectory
from socs.path_geometry import AABB, OBB


def test_rotated_box_and_axis_aligned_box_compare_symmetrically():
    scale = 1 / sqrt(2)
    box = OBB((0, 0, 0), ((scale, scale, 0), (-scale, scale, 0), (0, 0, 1)), (1, 0.1, 0.1))
    touching_line = AABB((0.5, 0.5, -0.05), (0.6, 0.6, 0.05))
    off_diagonal = AABB((0.5, -0.6, -0.05), (0.6, -0.5, 0.05))
    assert box.intersects(touching_line) and touching_line.intersects(box)
    assert not box.intersects(off_diagonal) and not off_diagonal.intersects(box)


def test_waypoint_sweep_contains_wrist_between_rotating_endpoint_poses():
    start, end = (0, 0, 0), (pi, 0, 0)
    trajectory = JointTrajectory((0, 5_000_000_000), (start, end))
    (sweep,) = waypoint_sweeps(trajectory, carrying=True)
    _, _, mid_wrist = forward_kinematics(pi / 2, 0, 0)
    probe = AABB(mid_wrist, mid_wrist)
    assert all(not probe.intersects(box)
               for pose in (start, end) for box in segment_sweep(pose, pose).regions)
    assert any(probe.intersects(box) for box in sweep.regions)
    assert waypoint_sweeps(JointTrajectory((0, 1), (start, end)), carrying=True) == (sweep,)
