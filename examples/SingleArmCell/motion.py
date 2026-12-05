"""Scripted pick-and-place motion for the schematic arm."""

from math import acos, atan2, cos, hypot, sin

PICK = (-0.68, -0.33, 0.84)
PLACE = (0.68, -0.33, 0.84)
SHOULDER = (0.0, 0.40, 1.17)
LINK_LENGTH = 0.62
PART_HEIGHT = 0.072
TRAY_HEIGHT = 0.024
TOOL_OFFSET = 0.14

CONTACT_HEIGHT = PICK[2] + TRAY_HEIGHT + PART_HEIGHT
TRANSFER_HEIGHT = 1.43
GRASP_TIME = 1.2
RELEASE_TIME = 6.4

# Each interval joins two tool positions with zero speed at the ends.
KEYFRAMES = (
    (0.0, (*PICK[:2], 1.13)),
    (GRASP_TIME, (*PICK[:2], CONTACT_HEIGHT)),
    (1.6, (*PICK[:2], CONTACT_HEIGHT)),
    (2.8, (*PICK[:2], TRANSFER_HEIGHT)),
    (5.0, (*PLACE[:2], TRANSFER_HEIGHT)),
    (6.2, (*PLACE[:2], CONTACT_HEIGHT)),
    (RELEASE_TIME, (*PLACE[:2], CONTACT_HEIGHT)),
    (7.5, (*PLACE[:2], 1.13)),
)
DURATION = KEYFRAMES[-1][0]
STRAIGHT_KEYFRAMES = tuple(
    (time, (x, y, CONTACT_HEIGHT) if 1.6 <= time <= 6.2 else (x, y, z))
    for time, (x, y, z) in KEYFRAMES
)


def tool_position(seconds, keyframes=KEYFRAMES):
    if seconds <= 0:
        return keyframes[0][1]
    for (start_time, start), (end_time, end) in zip(keyframes, keyframes[1:]):
        if seconds <= end_time:
            fraction = (seconds - start_time) / (end_time - start_time)
            eased = fraction * fraction * (3 - 2 * fraction)
            return tuple(a + (b - a) * eased for a, b in zip(start, end))
    return keyframes[-1][1]


def joint_angles(tool):
    """Solve the elbow-up joint angles for a downward tool."""
    x, y, z = tool
    wrist = (x, y, z + TOOL_OFFSET)
    dx, dy, dz = (value - origin for value, origin in zip(wrist, SHOULDER))
    radius = hypot(dx, dy)
    distance = hypot(radius, dz)
    if distance > 2 * LINK_LENGTH:
        raise ValueError("Tool position is beyond the schematic arm's reach.")
    yaw = atan2(dy, dx)
    half_bend = acos(distance / (2 * LINK_LENGTH))
    shoulder_angle = atan2(dz, radius) + half_bend
    elbow_angle = -2 * half_bend
    return yaw, shoulder_angle, elbow_angle


def arm_joints(tool):
    return forward_kinematics(*joint_angles(tool))


def forward_kinematics(yaw, shoulder_angle, elbow_angle):
    """Return shoulder, elbow and wrist for the schematic arm's three joints."""
    elbow_reach = LINK_LENGTH * cos(shoulder_angle)
    elbow_height = LINK_LENGTH * sin(shoulder_angle)
    forearm_angle = shoulder_angle + elbow_angle
    wrist_reach = elbow_reach + LINK_LENGTH * cos(forearm_angle)
    wrist_height = elbow_height + LINK_LENGTH * sin(forearm_angle)
    return (
        SHOULDER,
        (SHOULDER[0] + elbow_reach * cos(yaw),
         SHOULDER[1] + elbow_reach * sin(yaw), SHOULDER[2] + elbow_height),
        (SHOULDER[0] + wrist_reach * cos(yaw),
         SHOULDER[1] + wrist_reach * sin(yaw), SHOULDER[2] + wrist_height),
    )


def part_position(seconds, tool):
    if seconds < GRASP_TIME:
        x, y, z = *PICK[:2], CONTACT_HEIGHT
    elif seconds >= RELEASE_TIME:
        x, y, z = *PLACE[:2], CONTACT_HEIGHT
    else:
        x, y, z = tool
    return x, y, z - PART_HEIGHT / 2
