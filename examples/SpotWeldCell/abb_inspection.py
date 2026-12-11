"""Joint waypoints for top-down handling at a shared ABB inspection station."""

from math import acos, atan2, cos, hypot, pi, sin

PICK, SCANNED, PLACE = 1, 6, 10
PART_SIZE = .036
PART_OFFSET = .132
PAYLOAD = ("part envelope", (PART_OFFSET, 0, 0), (PART_SIZE,) * 3)
TRAY_RADIUS = .31
TRAY_ANGLE = -pi / 2
PICK_HEIGHT = .205
SCAN_HEIGHT = .27
SCAN_RADIUS = .065


def tray_center(base):
    (x, y, _), heading = base
    angle = heading + TRAY_ANGLE
    return x + TRAY_RADIUS * cos(angle), y + TRAY_RADIUS * sin(angle)


def tool_down(yaw, radial, height):
    """Solve IRB 120 joint angles for a vertical gripper and planar wrist."""
    wrist_height = height + .072 + .120 - .29
    upper, fore = .270, hypot(.302, .070)
    elbow_cos = (radial ** 2 + wrist_height ** 2 - upper ** 2 - fore ** 2) / (2 * upper * fore)
    if not -1 <= elbow_cos <= 1:
        raise ValueError("Inspection or tray target is outside the ABB arm's reach.")
    bend = acos(elbow_cos)
    shoulder = atan2(radial, wrist_height) - atan2(fore * sin(bend), upper + fore * cos(bend))
    elbow = bend - atan2(.302, .070)
    return yaw, shoulder, elbow, 0, pi / 2 - shoulder - elbow, 0


def inspection_path(base):
    distance = hypot(*base[0][:2])
    pick = tool_down(TRAY_ANGLE, TRAY_RADIUS, PICK_HEIGHT)
    lift = tool_down(TRAY_ANGLE, TRAY_RADIUS, PICK_HEIGHT + .09)
    tucked = tool_down(TRAY_ANGLE, .20, .33)
    inward = tool_down(0, .20, .33)
    scan = tool_down(0, distance - SCAN_RADIUS, SCAN_HEIGHT)
    times = (0, .65, 1.30, 2.0, 4.0, 5.3, 5.8, 7.1, 9.1, 9.8, 10.45, 11.10)
    return tuple(zip(times, (lift, pick, lift, tucked, inward, scan, scan,
                             inward, tucked, lift, pick, lift)))
