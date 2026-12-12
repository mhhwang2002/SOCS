"""Run a five-waypoint example on a schematic six-revolute-joint robot."""

from math import cos, radians, sin

from socs.devs.TESBase import PortValue
from socs.robots.serial_arm import JointRobot

WAYPOINTS_DEG = (
    (0.0, (-40, 25, -65, 0, 30, 0)),
    (1.0, (-20, 40, -75, 25, 15, -35)),
    (2.0, (5, 55, -90, 50, -10, -65)),
    (3.0, (25, 38, -75, 20, 15, -30)),
    (4.0, (40, 22, -60, -15, 30, 0)),
)
AXES = (2, 1, 1, 0, 1, 0)
LINKS = ((0, 0, .25), (.47, 0, 0), (.39, 0, 0),
         (.12, 0, 0), (.105, 0, 0), (.14, 0, 0))


def forward_kinematics(angles):
    """Return the base, joint centers, tool tip and a tool orientation marker."""
    origin = (0, 0, .18)
    basis = [(1, 0, 0), (0, 1, 0), (0, 0, 1)]
    joints = [origin]
    for axis, angle, offset in zip(AXES, angles, LINKS, strict=True):
        a, b = (axis + 1) % 3, (axis + 2) % 3
        u, v = basis[a], basis[b]
        c, s = cos(angle), sin(angle)
        basis[a] = tuple(c*x + s*y for x, y in zip(u, v))
        basis[b] = tuple(-s*x + c*y for x, y in zip(u, v))
        origin = tuple(value + sum(step * direction[i] for step, direction in zip(offset, basis))
                       for i, value in enumerate(origin))
        joints.append(origin)
    marker = tuple(value + .14 * direction for value, direction in zip(origin, basis[1]))
    return joints, marker


def replay(stop_at=None, *, speed_limits=(1.4,) * 6, acceleration_limits=(5.0,) * 6):
    """Return the live model and yield (time, event) as it executes."""
    points = tuple((time, tuple(map(radians, angles))) for time, angles in WAYPOINTS_DEG)
    robot = JointRobot("six-axis", points[0][1], speed_limits,
                       acceleration_limits=acceleration_limits)
    robot.set_init_total_state(0)

    def events():
        yield 0, "Idle"
        robot.Delta_x(PortValue("?path", ("five-waypoints", points)), 0)
        yield 0, "?path"
        waypoint_index = 0
        while robot.phase in {"Moving", "Braking"}:
            time = robot.tNext
            if robot.phase == "Moving" and stop_at is not None and stop_at <= time:
                robot.Delta_x(PortValue("?stop"), stop_at)
                yield stop_at, "?stop"
                continue
            at_waypoint = robot.phase == "Moving" and time == robot._variable.ends_at
            output = robot.Delta_y(time)
            if at_waypoint:
                waypoint_index += 1
            yield time, output.port if output else (
                f"waypoint {waypoint_index + 1}" if at_waypoint else "axis boundary"
            )

    return robot, events()


if __name__ == "__main__":
    robot, events = replay()
    for time, event in events:
        print(f"{time:5.2f} s  {event:15}  {' / '.join(robot.joint_phases())}")
