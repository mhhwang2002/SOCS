"""Start a plan-only MoveIt 2 Jazzy server for the SOCS schematic arm."""

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(__file__).resolve().parent
    parameters = {
        "robot_description": (config / "socs_arm.urdf").read_text(encoding="utf-8"),
        "robot_description_semantic": (config / "socs_arm.srdf").read_text(encoding="utf-8"),
        "robot_description_planning": {
            "joint_limits": {
                joint: {"has_acceleration_limits": True, "max_acceleration": 2.0}
                for joint in ("base_yaw", "shoulder_pitch", "elbow_pitch")
            },
        },
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": {
            "planning_plugins": ["ompl_interface/OMPLPlanner"],
            "request_adapters": [
                "default_planning_request_adapters/ResolveConstraintFrames",
                "default_planning_request_adapters/ValidateWorkspaceBounds",
                "default_planning_request_adapters/CheckStartStateBounds",
                "default_planning_request_adapters/CheckStartStateCollision",
            ],
            "response_adapters": [
                "default_planning_response_adapters/AddTimeOptimalParameterization",
                "default_planning_response_adapters/ValidateSolution",
            ],
            "planner_configs": {"RRTConnect": {"type": "geometric::RRTConnect", "range": 0.0}},
            "arm": {
                "planner_configs": ["RRTConnect"],
                "longest_valid_segment_fraction": 0.005,
            },
        },
        "allow_trajectory_execution": False,
    }
    return LaunchDescription([
        Node(package="moveit_ros_move_group", executable="move_group",
             namespace="socs_arm", output="screen", parameters=[parameters]),
        Node(package="moveit_ros_move_group", executable="move_group",
             namespace="socs_arm_b", output="screen", parameters=[parameters]),
    ])
