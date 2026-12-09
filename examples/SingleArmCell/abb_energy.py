"""Joint mechanical work and an assumed electrical-drive energy for IRB 120 motions."""

from dataclasses import dataclass
from json import loads
from math import ceil, cos, sin

from .abb_inspection import PART_OFFSET, PART_SIZE
from .abb_triangle import ASSET, SIM_ACCELERATION_LIMITS, SPEED_LIMITS
from .joint_profile import RAMP, plan_profiles

ZERO = (0., 0., 0.)
GRAVITY = (0., 0., -9.80665)


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def scale(v, amount):
    return tuple(x * amount for x in v)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y*w-z*v, z*u-x*w, x*v-y*u


def to_world(basis, local):
    return tuple(sum(vector[i] * value for vector, value in zip(basis, local)) for i in range(3))


@dataclass(frozen=True)
class Body:
    mass: float
    center: tuple
    inertia: tuple

    @classmethod
    def box(cls, mass, center, dimensions):
        x, y, z = dimensions
        return cls(mass, center, ((mass*(y*y+z*z)/12, 0, 0),
                                  (0, mass*(x*x+z*z)/12, 0),
                                  (0, 0, mass*(x*x+y*y)/12)))


GRIPPER_BODY = Body.box(.25, (.055, 0, 0), (.12, .094, .048))
CUBE = Body.box(.05, (PART_OFFSET, 0, 0), (PART_SIZE,) * 3)


def model():
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    inertial = loads(ASSET.with_name("inertial.json").read_text(encoding="utf-8"))["links"]
    return geometry["joints"], tuple(Body(item["mass"], item["center"], item["inertia"]) for item in inertial)


def joint_torques(joints, links, pose, speed, acceleration, *, loaded):
    """Newton–Euler inverse dynamics in world coordinates, with gravity."""
    basis = [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)]
    omega = alpha = origin_acc = ZERO
    wrenches = []
    for i, ((offset, axis), link, angle, velocity, accel) in enumerate(
        zip(joints, links, pose, speed, acceleration, strict=True)
    ):
        lever = to_world(basis, offset)
        origin_acc = add(origin_acc, add(cross(alpha, lever), cross(omega, cross(omega, lever))))
        axis_world = basis[axis]
        turning = scale(axis_world, velocity)
        alpha = add(alpha, add(scale(axis_world, accel), cross(omega, turning)))
        omega = add(omega, turning)
        a, b = (axis + 1) % 3, (axis + 2) % 3
        u, v = basis[a], basis[b]
        c, s = cos(angle), sin(angle)
        basis[a], basis[b] = add(scale(u, c), scale(v, s)), add(scale(u, -s), scale(v, c))

        def inertia_action(body, vector):
            local = tuple(dot(unit, vector) for unit in basis)
            return to_world(basis, tuple(dot(row, local) for row in body.inertia))

        force = moment = ZERO
        bodies = (link,)
        if i == len(links) - 1:
            bodies += (GRIPPER_BODY, CUBE) if loaded else (GRIPPER_BODY,)
        for body in bodies:
            r = to_world(basis, body.center)
            angular = add(cross(alpha, r), cross(omega, cross(omega, r)))
            f = scale(add(add(origin_acc, angular), scale(GRAVITY, -1)), body.mass)
            n = add(inertia_action(body, alpha), cross(omega, inertia_action(body, omega)))
            force = add(force, f)
            moment = add(moment, add(n, cross(r, f)))
        wrenches.append((lever, axis_world, force, moment))

    force = moment = ZERO
    torques = []
    for lever, axis, f, n in reversed(wrenches):
        force, moment = add(force, f), add(moment, n)
        torques.append(dot(axis, moment))
        moment = add(moment, cross(lever, force))
    return tuple(reversed(torques))


@dataclass(frozen=True)
class MechanicalWork:
    positive_j: float
    braking_j: float

    def electrical_wh(self, efficiency=.85, recovery=0.0):
        """Map actuator work to electrical Wh using assumed constant efficiencies."""
        if not 0 < efficiency <= 1 or not 0 <= recovery <= 1:
            raise ValueError("Efficiency must be in (0, 1] and recovery in [0, 1].")
        return (self.positive_j / efficiency - self.braking_j * recovery) / 3600


def work(result, *, step=.02):
    """Integrate signed joint power, keeping driving and braking work separate."""
    if not 0 < step < float("inf"):
        raise ValueError("Integration step must be finite and positive.")
    _, placements, schedule, _ = result
    placement_times = {event[1:].split("_")[0]: time for time, event in placements}
    joints, links = model()
    positive = negative = 0.0
    for motion in schedule:
        loaded = motion.time < placement_times[motion.arm]
        _, profiles = plan_profiles(motion.command.value[1], SPEED_LIMITS, SIM_ACCELERATION_LIMITS)
        for segment in profiles:
            duration = segment[0].duration
            ramp = duration * RAMP
            if not ramp:
                continue
            accelerations = (
                tuple((axis.cruise_speed - axis.entry_speed) / ramp for axis in segment),
                ZERO * 2,
                tuple((axis.exit_speed - axis.cruise_speed) / ramp for axis in segment),
            )
            for start, end, accel in zip((0, ramp, duration - ramp),
                                         (ramp, duration - ramp, duration), accelerations):
                samples = ceil((end - start) / step)
                dt = (end - start) / samples
                for index in range(samples):
                    t = start + (index + .5) * dt
                    pose, speed = zip(*(axis.at(t) for axis in segment))
                    torques = joint_torques(joints, links, pose, speed, accel, loaded=loaded)
                    for torque, velocity in zip(torques, speed):
                        energy = torque * velocity * dt
                        positive += max(energy, 0)
                        negative += max(-energy, 0)
    return MechanicalWork(positive, negative)
