"""Reusable joint motion planning and optional DEVS execution."""

from .motion_planner import MotionPlanner
from .trajectory import JointTrajectory

__all__ = ["JointRobot", "JointTrajectory", "MotionPlanner"]


def __getattr__(name):
    # Standalone planning does not require loading the DEVS engine.
    if name == "JointRobot":
        from .joint_robot import JointRobot
        return JointRobot
    raise AttributeError(name)
