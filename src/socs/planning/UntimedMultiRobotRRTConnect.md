# Untimed two-robot RRT-Connect

## Coordination planner

### Stop-tolerant passage limits

Each `yield_and_resume` candidate has a `yield_progress`. Other strategies leave it unset.
The planner divides each outbound leg and the passage into `progress_segments` slices
(default 100 per leg). At confirmed outbound waypoint i, `limits[i]` is the last
permitted passage waypoint. `allowed_pose(i)` returns its joint vector. Use the last
waypoint actually reached, rounding down within a leg. Never infer progress from
the nearest joint pose on a path that doubles back.

The CUDA SVH checks the passing prefix against all remaining outbound segments,
including the parked pose. With forward-only motion either arm may pause. For ABB
pose 1, B can advance to 85% immediately and to 100% once A reaches 57%.
These are authorization boundaries. The original path retains its motion stages.
An executor must reserve braking and tracking margins within the current permission
and can continue smoothly if permission expands before braking is needed.
Wait for both outbound and passage completion before returning. No execution
controller or timing model is applied by this lookup.

### Strategies

`UntimedMultiRobotPlanner` owns an `UntimedMultiRobotRRTConnect` solver. Call `plan(start, goal)` to obtain the four endpoint bits and a set of validated candidate paths. Each candidate records its strategy, the robot that completes its nominal motion first when applicable, its waiting posture, and whether it needed RRT.

- **Start wait.** Try the feasible nominal orders suggested by the endpoint bits.
- **Approach wait.** Find a jointly clear prefix by bisecting nominal progress. Try waiting poses along that prefix, and require both the passing leg and the waiting robot's subsequent leg to pass SVH validation. The candidate checker revalidates the complete approach.
- **Yield and resume.** For mutual goal interference, try joint perturbations for each yielding robot. Validate the yielding motion, the other robot's passage, and the resumed motion. A reachable yielding pose can also serve as a waypoint for an RRT connection.
- **RRT detour.** Use the internal solver when the structured candidates leave no route.

The approach search is bounded and its bisection estimates the boundary of a conservative SVH check. The executor can assign times to the validated alternatives. The ABB benchmark uses the existing stop-to-stop joint profile to score each candidate.

```powershell
python -m examples.SpotWeldCell.benchmark_abb_coordination --output examples/SpotWeldCell/abb_yield_results.json
```

[Coordination planner](untimed_multi_robot_planner.py) · [Original ABB run](../../../examples/SpotWeldCell/abb_coordination_results.json) · [Multiple yield poses](../../../examples/SpotWeldCell/abb_yield_results.json)

For each yielding arm the planner tries up to 24 offsets from the goal. It first varies one joint by ±0.55 rad, then samples two joints within ±0.9 rad, clipping to joint limits. It keeps poses at least 0.1 rad apart in Euclidean joint space. The passing arm traverses its full nominal edge while the yielding arm stays fixed. A direct move to the waiting pose is preferred, with the offset start as a fallback waypoint.

The ABB benchmark records joint-space arc lengths before and after passage and the scheduled passage start after all outbound stages. It flags nondominated yields across both orders using those three quantities and makespan. It retains dominated rows for comparison. The start time assumes full stops and does not optimize overlapping motion.

The benchmark design covers interior crossing, endpoint interference, and a mutual-goal deadlock resolved by a detour. [Planner test scenarios](UntimedMultiRobotRRTScenarios.md)

A node stores \(q=(q^{(1)},q^{(2)})\in\mathcal C_1\times\mathcal C_2\). Each edge can move both robots or hold one robot at its current configuration.

## Candidate edges

Given a target \(r\), let \(p\) be the nearest node and \(q=T[p]\). The joint-space distance is

\[
d(q,r)=\sqrt{\|r^{(1)}-q^{(1)}\|_2^2+\|r^{(2)}-q^{(2)}\|_2^2}.
\tag{1}
\]

For a move set \(M\in\{\{1,2\},\{1\},\{2\}\}\), keep the displacement of each moving robot and zero the remaining coordinates:

\[
\begin{aligned}
\Delta_M^{(i)}&=
\begin{cases}
r^{(i)}-q^{(i)}, & i\in M,\\
0, & i\notin M,
\end{cases}\\
q_M&=q+\min\!\left(1,\frac{\delta}{\|\Delta_M\|_2}\right)\Delta_M,
\qquad \|\Delta_M\|_2>0.
\end{aligned}
\tag{2}
\]

Here \(\delta>0\) bounds the length of one compound edge. When the step reaches a moving robot's target, copy that robot's target coordinates directly. Along an edge from \(q\) to \(q_M\), robot \(i\)'s configuration is

\[
q^{(i)}(u)=(1-u)q^{(i)}+u q_M^{(i)},\qquad 0\le u\le1.
\tag{3}
\]

For a waiting robot, \(q_M^{(i)}=q^{(i)}\). Its fixed occupancy is included in the edge check.

## Algorithm 1. EXTEND

~~~text
01  EXTEND(T, r, δ)
02      p ← NEAREST_NEIGHBOR(T, r)
03      q ← T[p]
04      if q = r: return (REACHED, p)
05      candidates ← ∅
06      for M ∈ ({1,2}, {1}, {2}):
07          if ‖Δ_M‖₂ > 0:
08              z ← STEER(q, r, M, δ)                         # Equation (2)
09              if d(z,r) < d(q,r): add (M,z) to candidates
10      remove duplicate endpoints, keeping the first proposal
11      parallel for (M,z) ∈ candidates:
12          valid[M] ← EDGE_FREE(q,z)                         # SVH at Algorithm 3, line 07
13      if no valid candidate: return (TRAPPED, NONE)
14      z ← valid endpoint minimizing d(z,r), ties by line 06
15      j ← INSERT(T, parent=p, configuration=z)
16      if z = r: return (REACHED, j)
17      return (ADVANCED, j)
~~~

All proposals in one call share the same parent. Line 09 requires strict progress, and line 14 adds at most one node. The single-robot candidates can pass even when the two-robot candidate is rejected.

## Algorithm 2. CONNECT

~~~text
01  CONNECT(T_other, r, δ, K_connect)
02      last ← NONE
03      for k ∈ {1,…,K_connect}:
04          status, j ← EXTEND(T_other, r, δ)
05          if status = REACHED: return (REACHED, j)
06          if status = TRAPPED:
07              if last exists: return (ADVANCED, last)
08              return (TRAPPED, NONE)
09          last ← j
10      return (ADVANCED, last)
~~~

The connection budget satisfies \(K_\mathrm{connect}\ge1\). When a call returns ADVANCED, the tree retains the newly inserted nodes and the outer search continues. The outer RRT-Connect joins the parent chains on REACHED. Each extension can choose a different move set, so a connection may move robot 1, then robot 2, and then both.

## Algorithm 3. EDGE_FREE

For robot \(i\), let \(\mathcal S_i\) contain the link-by-segment 26-DOP bounds. A stationary robot contributes one 26-DOP per link at its fixed pose. Each tree \(H_i=\operatorname{SVH}(\mathcal S_i)\) uses AABB internal nodes and 26-DOP leaves.

~~~text
01  EDGE_FREE(q, z)
02      if any sampled pose fails a robot-self or static-scene check:
03          return false                                     # CudaCollisionProbe on those pairs
04      parallel for i ∈ {1,2}:
05          S_i ← 26-DOP sweeps(q^(i),z^(i)) or fixed-pose bounds
06          H_i ← BUILD_OR_REUSE_SVH(S_i)
07      overlap ← CUDA_SVH_INTERSECT(H_1,H_2)                 # inter-robot swept volumes
08      return ¬overlap
~~~

Line 07 rejects an edge when its two SVHs overlap. In a single-robot proposal, the same query compares a moving SVH with a fixed-pose SVH. Fixed-pose trees can be reused across proposals and retries. [SVH construction and traversal](../spatial/CUDA_SWEPT_VOLUME.md) · [Existing RRT-Connect algorithms](RRTConnectAlgorithm.md)

## Python implementation

~~~python
from socs.planning import UntimedMultiRobotRRTConnect

planner = UntimedMultiRobotRRTConnect.from_scene(
    scene, kinematics=model, limits=joint_limits, connect_steps=64
)
path = planner.solve(start, goal, shortcut_path=False)
~~~

The scene constructor builds a CUDA probe for self and static-scene pairs and 26-DOP sweep generators for the two independent kinematic chains. The planner batches the sampled self and scene checks across candidate edges, then queries the SVHs of each surviving edge. Each call to `solve()` returns its first valid path. Disabling shortcutting keeps the separate extension stages. [Untimed planner implementation](untimed_multi_robot_rrt_connect.py)

## Optional endpoint-pattern bias

Pass `pattern_bias=True` to `solve()`. Before expanding the trees, `endpoint_pattern(start, goal)` compares each robot's start and goal occupancy against the other robot's nominal SVH and returns `(A start, A goal, B start, B goal)`. If a nominal serial order clears both endpoint comparisons, the corresponding mixed state is added to the sampling guides. When just one order qualifies, candidate ranking favors motion of its leading robot in the forward tree and the other robot in the backward tree. The ordinary sampling branch remains available.

For mutual goal interference, the planner first tries a bounded set of generic joint perturbations to find a parking motion. It checks each proposed leg with the standard validator. A complete validated detour becomes the first path. Otherwise a bounded number of reachable intermediate states become sampling guides. Each parking attempt consumes one target from the iteration budget and its elapsed time counts against the same planning deadline.

```powershell
python -m examples.SpotWeldCell.benchmark_abb_pattern_bias --output examples/SpotWeldCell/abb_pattern_bias_results.json
```

## Candidate paths for timed execution

The timed executor can assign a feasible schedule to each distinct Untimed path and compare the completion times. Different search seeds or move preferences can produce distinct paths, including paths where different robots move first. Preserve those stages when evaluating candidates. The schedule comparison can rank the candidate paths by makespan. A candidate collection API and timed scheduling are separate from this planner's single-path interface.
