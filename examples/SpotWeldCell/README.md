# Single-arm MoveIt 2 bridge

## Serial and batched RRT-Connect transfers with one, two, and four ABB arms

The comparison calls `solve(start, goal)` on `SerialRRTConnect` and `BatchedRRTConnect`, both configured with the same CUDA collision probe. Run it from the repository root.

~~~powershell
python -m pip install -e ".[collision-cuda]"
python -m examples.SpotWeldCell.batched_rrt_demo --robots 1 2 4 --seeds 10 --batch-size 4
~~~

- One arm uses the ABB raised-clamp detour and original STL link meshes.
- Two arms use the existing narrowed A–D door cell. Both arms approach their first weld from home.
- Four arms use the existing A–B–C–D door cell. The target uses the original first-approach poses at 0.6 s for A and C, and 1.2 s for B and D. These values select joint configurations; time is not an RRT state.

The door cases use the existing reduced link meshes, open welding-gun geometry, and sheet and fixtures. Only contact between an arm base and its own mounting support is excluded. All three direct transfers are blocked in the benchmark. Both planners use the same SOCS CUDA forward kinematics and triangle checker, CPU nearest-neighbor search, 0.00625 rad maximum joint sample spacing, and 2,500-sample budget. Timing ends at the first connected path, before the finer triangle verification at 0.003125 rad.

Both RRT benchmarks accept `--bvh-bounds` with `aabb`, `obb`, `sphere`, or `26-dop`. The default is `aabb`.

## Moving box with 500 ms and 1,000 ms planning cutoffs

With the SOCS CUDA dependency installed, run from the repository root.

```powershell
python -m examples.SpotWeldCell.moving_obstacle_demo --robots 1 2 4 --seeds 10
```

The same transfers use a 40 mm box that moves 80 mm along X and back every two seconds. The box starts at the same phase for both deadlines for each seed. The CUDA probe checks the original stationary meshes against robot triangles and the surface of the full box sweep against robot link triangles. Search uses Batched RRT-Connect with batch size 4, CPU nearest neighbors, and GPU FK. Search and fine triangle validation at 0.003125 rad count toward the deadline. Scene setup and kernel warm-up occur before timing.

The benchmark discards late results after the current collision query returns. The per-seed results record any elapsed-time overrun. After timing ends, a second CUDA probe replays each returned path with the box at its time-dependent position, including the planning wait at the start pose. The simulated execution uses piecewise-linear joint motion at up to 25% of the per-joint ABB speed limits, sampled at intervals of at most 20 ms and 0.003125 rad. This test assumes a known periodic motion and a fixed swept envelope throughout execution. The mesh query detects surface crossings. A fully enclosed link can pass the surface test.

## CUDA collision-test layouts

The single-arm layouts place two Stanford Bunnies and two Stanford Dragons around either an ABB IRB 120 or a Franka Panda. The ABB obstacles are scaled 1.5× and the Panda obstacles 2.5× from their initial fit, about the center of each ground footprint. Each enlarged obstacle intersects a robot link at one of the stored witness poses. The fleet layouts have ten robots of one type in two rows of five. The ABB base pitches are 0.64 m by 0.78 m and the Panda pitches are 0.68 m by 0.88 m. There are no obstacle meshes in the fleet layouts.

[ABB single arm](assets/layout_previews/abb-1.png) · [Panda single arm](assets/layout_previews/panda-1.png) · [ABB fleet](assets/layout_previews/abb-10.png) · [Panda fleet](assets/layout_previews/panda-10.png)

With Panda3D installed, regenerate the previews from the repository root.

```powershell
python -m examples.SpotWeldCell.cuda_layouts
```

[Stanford mesh provenance](../../src/socs/collision_probe/data/stanford_obstacles/README.md)

### CUDA bounds benchmark

Run all 16 combinations of the four layouts and four bounds. Each layout uses five poses. The single-arm layouts use the displayed pose and four obstacle witness poses. The fleets use the displayed pose and four alternating first-joint offsets. Timing covers the warmed five-pose query, including GPU FK and collision result retrieval.

```powershell
python -m examples.SpotWeldCell.benchmark_cuda_layouts --rounds 15 --output examples/SpotWeldCell/cuda_layout_all_pairs_results.json
```

The script writes the raw pose-level results to JSON and a 16-row summary to CSV.

## CUDA SVH plans for A–D and A–B–C–D

Run from the repository root with the CUDA extra installed and `src` on the Python path.

```powershell
python -m examples.SpotWeldCell.weld_svh_plan
python -m examples.SpotWeldCell.weld_svh_replay
```

Open [A–D](weld_svh_AD.html) or [A–B–C–D](weld_svh_ABCD.html) locally.
Both cases use the original door opening, all fixture mounts and the same
posture selection for the shared arms. The JSON beside each replay includes
one-based weld orders, open joint angles and gun twists indexed by weld number,
and the commanded joint and closure tracks. The schedule uses one-based command
numbers and 20 ms ticks. A prerequisite refers to another arm's completed
command. A short track holds its last pose until the last robot reaches home.

1. Filter seven gun twists and feasible IK branches per weld. Select postures
   by A* over the reference edge traversal, minimizing absolute joint travel.
2. Freeze those postures and score all 40,320 orders per arm using nominal
   motion costs including home. Keep both directions for coordination.
3. Repair transfers using the cell's fixture checks and RRT-Connect. The
   parking hints in `make_cases` are specific to this door. Compute joint and
   jaw sweeps for parked states and motions, query CUDA AABB/26-DOP SVHs,
   and refine positive pairs with padded OBB separating planes. Search
   feasible progress sequences for each direction and priority. The first
   feasible sequence per trial is scored by makespan and then total finish
   time. This bounded search gives no global optimality guarantee.

The DEVS controller releases dependent commands on actual completion reports.
The four-arm plan splits long transfers at up to 20-tick intervals for
earlier release. These checkpoints do not add dwell. The cell uses the
TimedWeldRobot interpolation and weld dwell, with nominal transfer times.
It does not model servo acceleration, braking or joint-space fillets.
Fixture clearance is checked over each segment with intended tip contact
allowed. CudaCollisionProbe independently samples arm pairs and nonadjacent
self pairs at 5 ms, using ABB link meshes and cuboid gun parts.

## A–D spot-weld replay

```powershell
python -m examples.SpotWeldCell.WeldTraffic --sweeping-rrt --animate
python -m examples.SpotWeldCell.WeldTraffic --timed-rrt --animate
```

The replay opens in Panda3D when installed, or in a local browser with WebGL 2.
The browser replay includes a timeline, pause and replay controls, and drag to orbit.

The coupled model samples for collisions every 5 ms by default and sends
`?collided` to the affected robots. With animation on, an overlap highlights both
robots in red and playback continues. Use `--no-collision-check` to skip this
diagnostic. Motion admission checks still apply.

## ABB IRB 120 DEVS replay in Panda3D

From the SOCS checkout, run this in a Python environment with SOCS and Panda3D:

```powershell
python -m examples.SpotWeldCell.abb_panda
```

Use **P** to pause, **R** to replay, **B** to switch between normal and braking
runs, and **G** to open or close the gripper. **U/D** double or halve playback
speed. At the high end, playback advances through DEVS events only.
Left-drag pans, right-drag orbits in the isometric view, and the wheel zooms.
The RMFS-style keyboard controls are
**T/I** for top/isometric, **+/-** to zoom, arrows to pan, **H** to toggle the
overlay while keeping simulation time visible, and **V** for wireframe/surface.
The viewer starts in surface mode.

Use `--brake --at 2.55 --screenshot abb.png` for an offscreen image.

### Three-arm coupled cell

```powershell
python -m examples.SpotWeldCell.abb_panda --triangle
python -m examples.SpotWeldCell.abb_panda --triangle --spacing 0.70
```

The dispatcher starts A, B, and C at 0, 0.35, and 0.70 seconds. The triangle
side defaults to 1.10 m. **O** toggles the collision boxes. Overlapping link or
gripper boxes are outlined in red. The checker compares boxes between arms at
50 Hz and at DEVS event times. It reports sampled OBB overlaps while the
simulation continues. Gripper openings are fixed in this test.

Use `python -m examples.SpotWeldCell.abb_panda --reserve` for the coupled
reservation controller. This mode defaults to a 1.30 m triangle. The controller
tries commands in FIFO order, reserves conservative 3D link and gripper
envelopes including braking space, and advances the reservation on robot
waypoint reports. The last reported pose remains occupied after a stop or
completion. At tighter spacing the controller may leave commands waiting
because an idle arm already occupies part of a requested sweep.

Use `python -m examples.SpotWeldCell.abb_panda --inspect` for the 0.78 m
shared inspection cell. Each arm picks up its own part, presents it at the
central station, and returns it to its tray. The displayed part follows the
gripper from the pickup waypoint to the placement waypoint. The reservation
covers the part envelope, finger travel and braking. Inspection is a simulated
dwell at the station. Fixture geometry is displayed separately from the
inter-arm collision check.

Use `python -m examples.SpotWeldCell.abb_panda --stack` to build and dismantle
a shared cube stack. All three arms can prepare their cubes at the same time.
A, B, and C stack from bottom to top, then A takes the top cube, B the middle,
and C the bottom. Each takes the recovered cube to its own tray. The controller
reserves the central transfers separately from the local handling commands.
The replay depicts kinematic grasps and placement.

Use `python -m examples.SpotWeldCell.abb_panda --st-rrt` to generate and replay
the staged placements with space-time RRT. Each arm starts with a cube and
receives only its start, placement and return poses. The planner generates
forward edges by simulating candidate commands in DEVS while previously planned
arms follow their committed commands. The three arms place in A/B/C order and
return empty. This demo checks arm OBBs and the central table at event times
and 40 ms sample intervals.

Use `python -m examples.SpotWeldCell.abb_panda --sp-rrt` to replay the
reference-guided variant with clearance waits. Run
`python -m examples.SpotWeldCell.abb_reference_rrt` to compare both variants
under the same fixture layout. The energy estimate uses the ROS-Industrial
link inertial data, a 0.25 kg gripper and 0.05 kg cube, 85% drive efficiency,
and either 0% or 30% recovery. It estimates drive energy using rigid-body
joint work and excludes standby electrical load.

Add `--pass-through` to `--sp-rrt` to try removing A's first calculated
approach stop. The demo checks the modified motion against the entire timed
cell replay before playback. If the shortcut fails, it tries going through the
original waypoint with continuous joint velocity. Both trials preserve the
placement and return schedule.

The planning example moves a carried part from above PICK to above PLACE. The
planner receives joint targets, the worktable and the fixed fixture. It can
choose its own intermediate states. The URDF uses the schematic SOCS arm's
three active joints and three mimic joints to keep the tool aligned with the
cell. The payload is part of the tool's collision geometry.

## ROS 2 Jazzy with MoveIt 2 installed

From the SOCS checkout on the ROS host, start the planning server:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ./examples/SpotWeldCell/moveit/planning.launch.py
```

In a second terminal in the same checkout, generate a trajectory:

```bash
source /opt/ros/jazzy/setup.bash
python3 -m examples.SpotWeldCell.moveit_bridge --output moveit_transfer.json
```

The bridge applies the fixed scene and requests an OMPL RRT-Connect plan.
It creates the file only on success. Use a new output name for another plan.

## Validate and replay in SOCS

Make the JSON file available in the SOCS checkout on the viewing machine.
With SOCS and Panda3D available in that Python environment, run:

```powershell
python -m examples.SpotWeldCell --trajectory moveit_transfer.json --carrying --validate
python -m examples.SpotWeldCell --trajectory moveit_transfer.json --show-sweeps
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
python3 -m examples.SpotWeldCell.moveit_bridge --arm A --output moveit_arm_a.json
python3 -m examples.SpotWeldCell.moveit_bridge --arm B --output moveit_arm_b.json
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
