"""Conservative, time-independent OBB sweeps for the schematic arm."""

from math import ceil, cos, sin

from socs.path_geometry import OBB, Sweep

from .motion import LINK_LENGTH, PART_HEIGHT, TOOL_OFFSET, forward_kinematics

WORLD_AXES = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def link_box(start, end, yaw, pitch, width, margin):
    center = tuple((a + b) / 2 for a, b in zip(start, end))
    axes = (
        (cos(yaw) * cos(pitch), sin(yaw) * cos(pitch), sin(pitch)),
        (-sin(yaw), cos(yaw), 0),
        (-cos(yaw) * sin(pitch), -sin(yaw) * sin(pitch), cos(pitch)),
    )
    # The transverse radius encloses the square cross section at any roll.
    radius = width / 2 ** 0.5
    return OBB(center, axes, (LINK_LENGTH / 2 + margin, radius + margin, radius + margin))


def segment_sweep(start, end, *, carrying=False):
    """Enclose one linearly interpolated joint segment in a set of OBBs."""
    change = tuple(abs(b - a) / 2 for a, b in zip(start, end))
    yaw, pitch, bend = ((a + b) / 2 for a, b in zip(start, end))
    shoulder, elbow, wrist = forward_kinematics(yaw, pitch, bend)
    # Bound the displacement of each centerline point from its midpoint pose
    # with maximum moment arms multiplied by the half-segment angle changes.
    elbow_margin = LINK_LENGTH * sum(change[:2])
    wrist_margin = 2 * elbow_margin + LINK_LENGTH * change[2]
    tool_center = (wrist[0], wrist[1], wrist[2] - 0.058)
    boxes = [
        OBB(shoulder, WORLD_AXES, (0.075,) * 3),
        link_box(shoulder, elbow, yaw, pitch, 0.11, elbow_margin),
        OBB(elbow, WORLD_AXES, (0.07 + elbow_margin,) * 3),
        link_box(elbow, wrist, yaw, pitch + bend, 0.085, wrist_margin),
        OBB(tool_center, WORLD_AXES, tuple(size + wrist_margin for size in (0.121, 0.048, 0.11))),
    ]
    if carrying:
        part = (wrist[0], wrist[1], wrist[2] - TOOL_OFFSET - PART_HEIGHT / 2)
        sizes = (0.07, 0.055, PART_HEIGHT / 2)
        boxes.append(OBB(part, WORLD_AXES, tuple(size + wrist_margin for size in sizes)))
    return Sweep(3, tuple(boxes))


def segment_subsweeps(start, end, *, carrying=False):
    """Return equal subdivisions in joint progress, independent of timing."""
    delta = tuple(b - a for a, b in zip(start, end))
    count = max(1, ceil(max(map(abs, delta)) / 0.05))
    points = [start]
    for index in range(1, count):
        points.append(tuple(a + d * (index / count) for a, d in zip(start, delta)))
    points.append(end)
    return tuple(segment_sweep(a, b, carrying=carrying) for a, b in zip(points, points[1:]))


def waypoint_sweeps(trajectory, *, carrying=False):
    """Return one timeless sweep per adjacent pair of original waypoints."""
    return tuple(
        Sweep(3, tuple(box for piece in segment_subsweeps(start, end, carrying=carrying)
                       for box in piece.regions))
        for start, end in zip(trajectory.positions, trajectory.positions[1:])
    )
