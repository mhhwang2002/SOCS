# Untimed planner test scenarios

The test set covers two robots with fixed start and goal configurations. Each case starts with interfering nominal swept volumes. A planar route sketch defines the intended geometry before selecting a robot model. Use the nominal routes to classify the case and to validate its expected ordering. Allow the planner to generate alternative paths in configuration space.

Let \(P_i\) be robot \(i\)'s nominal path, \(S_i\) its SV, and \(B_i^s,B_i^t\) its start and goal occupancy. Endpoint interference means an overlap of the occupied volume and the other robot's SV. Use robots small enough that both the joint start and joint goal are collision-free in each scene.

| Case | Nominal route sketch | Expected result |
| --- | --- | --- |
| 1. Interior crossing | A travels from \((-2,0)\) to \((2,0)\). B travels from \((0,-2)\) to \((0,2)\). Their paths cross at the origin and all endpoint occupancies are clear of the other SV. | Either crossing order is feasible. Check that both orderings are realizable when collecting candidate paths. |
| 2.1. Start interference | A starts at \((0,0)\) and leaves toward \((0,0.5)\). B travels from \((-0.5,0)\) to \((2,0)\). \(B_A^s\) overlaps \(S_B\) and the other endpoint occupancies are clear of the other SV. | A clears the shared area before B crosses it. A feasible path may let B approach while A clears the crossing. |
| 2.2. Goal interference | A starts at \((0,0.5)\) and ends at \((0,0)\). B travels from \((-2,0)\) to \((0.5,0)\). \(B_A^t\) overlaps \(S_B\) and the other endpoint occupancies are clear of the other SV. | B clears the shared area before A settles at its goal. |
| 3. Mutual goal interference with detour | In a one-lane straight corridor, A goes from \((-2,0)\) to \((1,0)\), B from \((2,0)\) to \((-1,0)\). Each goal occupancy intersects the other nominal SV. An upper bypass connects the corridor at \(x=-1.5\) and \(x=1.5\). | With both robots restricted to their nominal routes, the initial order \(x_A<x_B\) must reverse to reach the goals. Forward motion and waiting in one lane cannot realize that reversal. With the bypass available, A can take it, wait near \((0,1)\) while B passes below and reaches its goal, then return via \(x=1.5\) and reach \(x=1\). |

The case 3 bypass and its entrances must provide clearance for the selected robot footprints. The upper bypass can follow the polyline \((-1.5,0),(-1.5,1),(1.5,1),(1.5,0)\). Keep the physical corridor and robot geometry identical when comparing fixed-route execution with unrestricted planning.

Verify start and goal clearance, the nominal endpoint interference pattern, and at least one independently checked full solution for each scene. For case 3, also confirm that a returned path uses the bypass or another route outside the nominal corridor. Repeat cases 2.1 and 2.2 with robot identities exchanged to check that the planner's tie order does not favor a single label.

The executable fixtures use planar translating squares with a 0.24 m side. All four direct, simultaneous transfers collide. The runner verifies one reference solution per case, both crossing orders for case 1, and the reversed robot roles for cases 2.1 and 2.2. Pass the CUDA flag to check the 26-DOP bounds with SVH alongside the continuous translating-square reference. [Executable fixtures](../../../examples/RMFS/untimed_svh_scenarios.py)

~~~powershell
$env:PYTHONPATH = "$PWD\src"
python -m examples.RMFS.untimed_svh_scenarios
~~~

For the CUDA run, install the CUDA extra in a compatible Python environment and run from the repository root.

~~~powershell
python -m pip install -e ".[collision-cuda]"
python -m examples.RMFS.untimed_svh_scenarios --cuda
~~~

To search for paths with `UntimedMultiRobotRRTConnect`, run the same fixtures in planner mode. This uses CUDA SVH for inter-robot validation and the planar lane geometry for the static environment. The bypass case samples target points on the allowed lane centerlines. Search receives the lane geometry and the start and goal states. The stored reference paths are used by fixture validation. Returned paths are checked with continuous square intersection tests and against the allowed lane regions.

~~~powershell
python -m examples.RMFS.untimed_svh_scenarios --plan --seed 7
~~~

`--plan` requires CuPy, just like `--cuda`. Use the same CUDA Python environment for both.

## Timed comparison of candidate paths

Run five seeds per scene and retain each distinct path. The executor uses the empty RMFS translation limits (2 m/s maximum speed and 0.41 m/s² acceleration and braking). In each stage, the longer move determines the common normalized progress profile. Both robots start and end that stage at rest, and a waiting robot holds its position. The model uses translating squares with fixed orientation. Candidate ranking uses the resulting simulated makespan.

| Case | Seed 7 (s) | Seed 8 (s) | Seed 9 (s) | Seed 10 (s) | Seed 11 (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Interior crossing | 26.481 | **25.804** | 26.680 | 26.731 | 26.468 |
| Start interference | 14.821 | 13.475 | **13.403** | 14.945 | 13.572 |
| Goal interference | **14.835** | 15.018 | 14.927 | 15.594 | 14.964 |
| Mutual goal interference and detour | 49.511 | 52.022 | 47.941 | 51.715 | **46.287** |

~~~powershell
python -m examples.RMFS.timed_untimed_svh_benchmark --output examples/RMFS/Tests/results/timed_untimed_svh_benchmark.json
~~~

[Candidate paths and execution stages](../../../examples/RMFS/Tests/results/timed_untimed_svh_benchmark.json)

## Two ABB IRB 120 arms

The four nontrivial cases also have articulated layouts using two real ABB IRB 120 link meshes. The arms face each other. Only joint 1 moves on each nominal path. The table lists each arm's start and goal joint-1 angles in degrees.

| Case | Base spacing (m) | A start → goal | B start → goal | Endpoint bits | Valid nominal serial orders |
| --- | ---: | ---: | ---: | --- | --- |
| Interior crossing | 0.80 | 60 → −50 | 60 → −70 | 0000 | Both orders |
| Start interference | 0.70 | 30 → 130 | −70 → 60 | 1000 | A then B |
| Goal interference | 0.70 | −120 → −10 | −40 → 80 | 0100 | B then A |
| Mutual goal interference | 0.70 | 80 → −20 | 80 → −20 | 0101 | — |

The layout checker verifies clear compound endpoints, the endpoint bits with CUDA 26-DOP SVHs, and inter-robot triangle intersections on the direct simultaneous path. For the mutual-goal case, it also verifies a reference path in which B folds at the start, changes its base angle while folded, lets A move, and unfolds at the goal. The reference path is supplied to the checker. [Layout code](../../../examples/SpotWeldCell/untimed_abb_layouts.py) · [Validation results and reference detour](../../../examples/SpotWeldCell/untimed_abb_layouts_results.json)

~~~powershell
python -m examples.SpotWeldCell.untimed_abb_layouts --output examples/SpotWeldCell/untimed_abb_layouts_results.json
~~~

### Selecting an ABB path by execution time

Run five independent Untimed searches per layout. Also try routing through each robot-first intermediate configuration when that state is valid. Each leg can reroute if its direct connection is blocked. In the mutual-goal layout, evaluate a separate search through the already verified fold-and-turn waypoints. Report the guided result alongside the independent searches.

Each path gives an ordered graph of candidate shortcuts. The executor assigns each valid edge a rest-to-rest duration with one normalized progress variable for all 12 joints, using the ABB IRB 120 velocity limits and the SOCS acceleration model of 5 rad/s². A shortest-path pass selects a minimum-duration subsequence of the candidate's waypoints. Shortcuts use the complete 26-DOP SVHs, built from subdivisions of the entire edge. A separate triangle check samples the chosen path at a maximum joint interval of 0.0015625 rad. The selected route is the best verified candidate under this timing model.

| Layout | Fastest independent search (s) | Fastest across all candidates (s) | Selected strategy | Selected stages |
| --- | ---: | ---: | --- | ---: |
| Interior crossing | 2.271 | 2.271 | Compound seed 11 | 2 |
| Start interference | 2.010 | 2.010 | Compound seed 7 | 2 |
| Goal interference | 2.374 | 2.374 | Compound seed 7 | 3 |
| Mutual goal interference | 3.137 | 2.592 | Verified fold-and-turn waypoint guides | 3 |

~~~powershell
python -m examples.SpotWeldCell.benchmark_untimed_abb_paths --output examples/SpotWeldCell/untimed_abb_path_results.json
~~~

[All ABB candidates and stage timings](../../../examples/SpotWeldCell/untimed_abb_path_results.json)

### Baseline versus automatic endpoint-pattern bias

Both methods use seeds 7–11, a 2,500-target budget, a 10 s planning deadline and the same swept-edge subdivision. First-path timing includes pattern classification and parking attempts. Both methods use the same finer triangle validation and offline shortcut timing.

| Layout | Bits | Verified paths (baseline / bias) | Median first path (ms, baseline / bias) | Best execution (s, baseline / bias) |
| --- | --- | --- | --- | --- |
| Interior crossing | 0000 | 5/5 · 5/5 | 1434.1 / 389.8 | 2.271 / 2.402 |
| Start interference | 1000 | 5/5 · 5/5 | 171.4 / 117.5 | 2.010 / 2.277 |
| Goal interference | 0100 | 5/5 · 5/5 | 159.5 / 120.8 | 2.374 / 2.382 |
| Mutual goal interference | 0101 | 5/5 · 5/5 | 2053.5 / 316.7 | 3.137 / 2.795 |

[Per-seed timings and paths](../../../examples/SpotWeldCell/abb_pattern_bias_results.json)
