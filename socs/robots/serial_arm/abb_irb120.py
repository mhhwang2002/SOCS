"""Joint motion parameters for simulating the ABB IRB 120."""

from math import radians

# ABB 3HAC035960-001, revision W, section 1.8.3.
SPEED_LIMITS_DEG_S = (250, 250, 250, 320, 320, 420)
# Simulation assumption for ramping and braking, in rad/s².
SIM_ACCELERATION_LIMITS = (5.0,) * 6
SPEED_LIMITS = tuple(map(radians, SPEED_LIMITS_DEG_S))
JOINT_LIMITS = tuple((radians(lo), radians(hi)) for lo, hi in (
    (-165, 165), (-110, 110), (-110, 70), (-160, 160), (-120, 120), (-400, 400),
))
