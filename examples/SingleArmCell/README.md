# Single-arm MoveIt 2 bridge

The planning example moves a carried part from above PICK to above PLACE. The
planner receives joint targets, the worktable and the fixed fixture. It can
choose its own intermediate states. The URDF uses the schematic SOCS arm's
three active joints and three mimic joints to keep the tool aligned with the
cell. The payload is part of the tool's collision geometry.

## ROS 2 Jazzy with MoveIt 2 installed

From the SOCS checkout on the ROS host, start the planning server:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ./examples/SingleArmCell/moveit/planning.launch.py
```

In a second terminal in the same checkout, generate a trajectory:

```bash
source /opt/ros/jazzy/setup.bash
python3 -m examples.SingleArmCell.moveit_bridge --output moveit_transfer.json
```

The bridge applies the fixed scene and requests an OMPL RRT-Connect plan.
It creates the file only on success. Use a new output name for another plan.

## Validate and replay in SOCS

Make the JSON file available in the SOCS checkout on the viewing machine.
With SOCS and Panda3D available in that Python environment, run:

```powershell
python -m examples.SingleArmCell --trajectory moveit_transfer.json --carrying --validate
python -m examples.SingleArmCell --trajectory moveit_transfer.json --show-sweeps
```

The bridge exports MoveIt's waypoint positions and timestamps. SOCS replays
them using its position-only linear joint interpolation, so validate the
imported motion separately before using its sweeps. The AABB validation can
flag conservative overlaps. The launch runs in plan-only mode.

## Two-arm cell

The same launch starts one isolated planning server per arm. Both servers
receive the shared table and one fixed fixture in front of each arm, expressed
in their respective base coordinates. Export the two plans separately:

```bash
python3 -m examples.SingleArmCell.moveit_bridge --arm A --output moveit_arm_a.json
python3 -m examples.SingleArmCell.moveit_bridge --arm B --output moveit_arm_b.json
```

Replay both plans together in SOCS:

```powershell
python -m examples.MultiArmCell --trajectory-a moveit_arm_a.json --trajectory-b moveit_arm_b.json --animate profile
```

Each MoveIt instance plans against the fixed table and fixture. SOCS then
checks arm-to-arm reservations and chooses the start times. Profile replay
uses the supplied segment durations with SOCS's phase-synchronized motion
law within each segment. If the fixed paths cannot be scheduled without
overlap, SOCS reports unfinished routes.
