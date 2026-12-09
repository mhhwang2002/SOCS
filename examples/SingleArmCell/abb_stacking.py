"""Top-down ABB trajectories for building and dismantling one cube stack."""

from dataclasses import dataclass
from math import hypot

from .abb_inspection import PART_OFFSET, PART_SIZE, PICK_HEIGHT, TRAY_ANGLE, TRAY_RADIUS, tool_down

STACK_TABLE_TOP = .175
STAGES = ("prepare", "stack", "retrieve", "return")


@dataclass(frozen=True)
class StackJob:
    path: tuple
    marker: tuple[int, str]


def stack_height(level):
    """World z coordinate of the center of the cube at this stack level."""
    return STACK_TABLE_TOP + (level + .5) * PART_SIZE


def stack_jobs(base, level):
    distance = hypot(*base[0][:2])
    pick = tool_down(TRAY_ANGLE, TRAY_RADIUS, PICK_HEIGHT)
    lift = tool_down(TRAY_ANGLE, TRAY_RADIUS, PICK_HEIGHT + .09)
    tucked = tool_down(TRAY_ANGLE, .20, .33)
    inward = tool_down(0, .20, .33)
    above = tool_down(0, distance, .325)

    def shared(target_level):
        contact = tool_down(0, distance, stack_height(target_level) + PART_OFFSET - .120)
        times = (0, .70, 2.70, 4.80, 5.60, 6.40, 8.50, 10.50, 11.20)
        return tuple(zip(times, (lift, tucked, inward, above, contact, above, inward, tucked, lift)))

    return {
        "prepare": StackJob(tuple(zip((0, .65, 1.30), (lift, pick, lift))), (1, "pick")),
        "stack": StackJob(shared(level), (4, "stacked")),
        "retrieve": StackJob(shared(2 - level), (4, "retrieved")),
        "return": StackJob(tuple(zip((0, .65, 1.30), (lift, pick, lift))), (1, "place")),
    }
