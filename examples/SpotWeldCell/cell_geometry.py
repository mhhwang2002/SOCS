"""Fixed geometry shared by Panda3D and the MoveIt planning scene."""

FIXTURE_CENTER = (0.0, -0.33, 1.01)
FIXTURE_SIZE = (0.36, 0.44, 0.34)
TABLE_CENTER = (0.0, 0.0, 0.81)
TABLE_SIZE = (2.12, 1.40, 0.06)
OBSTACLES = (
    ("fixed-fixture", FIXTURE_CENTER, FIXTURE_SIZE),
    ("worktable", TABLE_CENTER, TABLE_SIZE),
)
ARM_OFFSETS = {"A": 0.0, "B": -1.30}
DUAL_OBSTACLES = (
    ("fixture-a", FIXTURE_CENTER, FIXTURE_SIZE),
    ("fixture-b", (FIXTURE_CENTER[0] + ARM_OFFSETS["B"], *FIXTURE_CENTER[1:]), FIXTURE_SIZE),
    ("worktable", (-0.65, 0.04, 0.81), (3.20, 1.48, 0.06)),
)
