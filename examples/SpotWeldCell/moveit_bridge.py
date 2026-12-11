"""Request a plan-only MoveIt trajectory and export it for SOCS."""

import argparse
import json
from pathlib import Path

from .cell_geometry import ARM_OFFSETS, DUAL_OBSTACLES, OBSTACLES
from .motion import PICK, PLACE, joint_angles
from .trajectory import JOINT_NAMES, parse_trajectory

NAMESPACE = "/socs_arm"
TRANSFER_HEIGHT = 1.00


def transfer_endpoints():
    return tuple(joint_angles((*point[:2], TRANSFER_HEIGHT)) for point in (PICK, PLACE))


def trajectory_document(trajectory):
    """Export the time-stamped positions for SOCS linear replay."""
    document = {
        "joint_names": list(trajectory.joint_names),
        "points": [
            {
                "positions": list(point.positions),
                "time_from_start": {
                    "sec": point.time_from_start.sec,
                    "nanosec": point.time_from_start.nanosec,
                },
            }
            for point in trajectory.points
        ],
    }
    parse_trajectory(document)
    if len(document["points"]) < 2:
        raise ValueError("MoveIt returned fewer than two trajectory points.")
    return document


def planning_cell(arm):
    if arm is None:
        return NAMESPACE, OBSTACLES
    offset = ARM_OFFSETS[arm]
    namespace = NAMESPACE if arm == "A" else "/socs_arm_b"
    obstacles = tuple((name, (x - offset, y, z), size)
                      for name, (x, y, z), size in DUAL_OBSTACLES)
    return namespace, obstacles


def request_plan(arm=None):
    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MoveItErrorCodes
    from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan
    from shape_msgs.msg import SolidPrimitive

    namespace, obstacles = planning_cell(arm)

    def call(node, service_type, service_name, request, timeout):
        client = node.create_client(service_type, f"{namespace}/{service_name}")
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"{namespace}/{service_name} is unavailable. Start planning.launch.py first.")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"{service_name} timed out.")
        return future.result()

    rclpy.init()
    try:
        node = rclpy.create_node("socs_plan_export")
        try:
            scene = ApplyPlanningScene.Request()
            scene.scene.is_diff = True
            scene.scene.robot_state.is_diff = True
            for name, center, size in obstacles:
                obstacle = CollisionObject()
                obstacle.header.frame_id = "cell"
                obstacle.id = name
                obstacle.operation = CollisionObject.ADD
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = center
                pose.orientation.w = 1.0
                obstacle.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
                obstacle.primitive_poses = [pose]
                scene.scene.world.collision_objects.append(obstacle)
            if not call(node, ApplyPlanningScene, "apply_planning_scene", scene, 10.0).success:
                raise RuntimeError("MoveIt rejected the fixed workcell geometry.")

            request = GetMotionPlan.Request()
            plan = request.motion_plan_request
            plan.group_name = "arm"
            plan.pipeline_id = "ompl"
            plan.planner_id = "RRTConnect"
            plan.allowed_planning_time = 5.0
            plan.num_planning_attempts = 3
            plan.max_velocity_scaling_factor = 0.5
            plan.max_acceleration_scaling_factor = 0.5
            start, goal = transfer_endpoints()
            plan.start_state.joint_state.name = list(JOINT_NAMES)
            plan.start_state.joint_state.position = list(start)
            plan.start_state.is_diff = False
            plan.goal_constraints = [Constraints(joint_constraints=[
                JointConstraint(joint_name=name, position=angle, tolerance_above=0.001,
                                tolerance_below=0.001, weight=1.0)
                for name, angle in zip(JOINT_NAMES, goal)
            ])]
            response = call(node, GetMotionPlan, "plan_kinematic_path", request, 30.0).motion_plan_response
            if response.error_code.val != MoveItErrorCodes.SUCCESS:
                raise RuntimeError(f"MoveIt planning failed (error code {response.error_code.val}).")
            return trajectory_document(response.trajectory.joint_trajectory)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path, help="Destination for SOCS trajectory JSON.")
    parser.add_argument("--arm", choices=("A", "B"), help="Plan for this arm in the two-arm cell.")
    args = parser.parse_args()
    try:
        document = request_plan(args.arm)
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(document, stream, indent=2)
            stream.write("\n")
    except ImportError as error:
        parser.exit(1, f"ROS 2 Jazzy and MoveIt 2 must be available to this Python: {error}\n")
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"{error}\n")
    print(f"Wrote {len(document['points'])} MoveIt trajectory points to {args.output}")


if __name__ == "__main__":
    main()
