# SOCS RRT-Connect

The two-robot Untimed design uses both-robot and single-robot motion candidates in each extension. [Untimed two-robot RRT-Connect](UntimedMultiRobotRRTConnect.md)

SOCS grows two trees in joint configuration space, one rooted at the start and the other at the goal. An extension takes one bounded step toward a sample. A connection repeats that step in the opposite tree until the trees meet or collision blocks further progress. The serial implementation processes one target at a time. The batched implementation validates candidate edges from several targets in the same CUDA query.

## Python interface

Both planners accept a collision probe and joint limits at construction. Both expose `solve(start, goal)`, `edge_free(start, goal)`, and `edges_free(edges)`.

```python
from socs.collision_probe import CudaCollisionProbe
from socs.planning import BatchedRRTConnect, SerialRRTConnect

probe = CudaCollisionProbe(scene, kinematics=model)
serial = SerialRRTConnect(probe, limits=joint_limits)
batched = BatchedRRTConnect(probe, limits=joint_limits, batch_size=32)
serial_path = serial.solve(start, goal)
batched_path = batched.solve(start, goal)
```

The callback-based `rrt_connect()` function remains available to callers that already supply their own edge validator. [Serial planner](serial_rrt_connect.py) · [Batched planner](batched_rrt_connect.py)

## Inputs and notation

| Symbol | Meaning |
| --- | --- |
| `D ∈ ℤ, D ≥ 1` | Number of joint coordinates. For multiple robots, concatenate their joint vectors in kinematic model order. |
| `q_start, q_goal ∈ Q ⊆ ℝᴰ` | Start and goal joint configurations in radians. |
| `Q = [ℓ_1, u_1] × … × [ℓ_D, u_D]` | Box of joint limits used for uniform sampling. For joint `j`, `ℓ_j ≤ u_j` are its lower and upper limits. |
| `δ ∈ ℝ, δ > 0` | Maximum extension length. For parent configuration `q_p` and proposed endpoint `q`, `‖q − q_p‖₂ ≤ δ`. Both planners default to 0.30 rad. |
| `K ∈ ℤ, K ≥ 1` | Budget for sampled extension targets. Both planners default to 2,500. Greedy connection steps do not consume this budget. |
| `B ∈ ℤ, B ≥ 1` | Maximum extension targets per round. With `K_rem` targets left, the batch size for that round is `n = min(B, K_rem)`. The batched planner defaults to 32. |
| `h ∈ ℝ, h > 0` | Maximum per-joint spacing between consecutive collision samples `q_i` and `q_{i+1}` on an edge, so `‖q_{i+1} − q_i‖∞ ≤ h`. Both planners default to 0.025 rad. |
| `P ∈ ℤ, P ≥ 1` | Maximum pose samples per collision-query chunk. Both planners default to 1,024. |
| `T_s = (V_s, E_s), T_g = (V_g, E_g)` | Trees rooted at `q_start` and `q_goal`, respectively. Each node `v` stores a configuration `q_v ∈ Q` and a parent index, with no parent for the root. |

For a target `r`, `PROPOSE(T, r)` finds the node `p` nearest to `r` by Euclidean distance. It returns `(p, r, true)` if the distance is at most `δ`. Otherwise it returns `(p, T[p] + δ(r − T[p]) / ‖r − T[p]‖₂, false)`. The Boolean indicates whether the proposed endpoint reaches the target, subject to edge validation.

`SAMPLE(T_other)` chooses the opposite tree root with probability 0.12. If that choice falls through and guides are available, it chooses a uniformly random guide with conditional probability 0.55. Otherwise it calls the optional custom sampler and uses a uniform sample in `Q` if the sampler is absent or returns no target.

## Algorithm 1. Serial RRT-Connect

```text
 1  SERIAL-RRT-CONNECT(q_start, q_goal, K, EDGE-FREE)
 2      require both start and goal to be collision-free
 3      if EDGE-FREE(q_start, q_goal)
 4          return [q_start, q_goal]
 5      T_s, T_g ← TREE(q_start), TREE(q_goal)
 6      T_active, T_other ← T_s, T_g

 7      repeat K times
 8          r ← SAMPLE(T_other)
 9          parent ← NEAREST_NEIGHBOR(T_active, r)
10          new_node ← EXTEND(T_active, parent, r, EDGE-FREE)
11          if new_node exists
12              target ← CONFIGURATION(new_node)
13              repeat                         # Grow the other tree toward target
14                  parent ← NEAREST_NEIGHBOR(T_other, target)
15                  meeting_node ← EXTEND(T_other, parent, target, EDGE-FREE)
16                  if meeting_node does not exist
17                      break
18                  if CONFIGURATION(meeting_node) = target
19                      return FINISH(T_s, T_active, new_node, T_other, meeting_node)
20          swap T_active and T_other
21      return FAILURE

22  EXTEND(T, parent, target, EDGE-FREE)
23      from ← CONFIGURATION(parent)
24      if from = target
25          return parent
26      candidate ← STEER(from, target, δ)
27      if EDGE-FREE(from, candidate)
28          return INSERT(T, parent, candidate)
29      return NONE
```

`STEER` takes a step of at most `δ` toward the target, using the same interpolation as `PROPOSE` above. The connection loop keeps the target fixed and searches the updated opposite tree for the nearest node before every step.

The Python implementation combines nearest-neighbor selection and steering inside `EXTEND` and carries the target-reached flag in its return value. It checks each endpoint with a zero-length call to `EDGE-FREE`. The SpotWeldCell comparison uses `SerialRRTConnect` to submit one edge at a time, with the poses along that edge checked in CUDA. [Serial planner](serial_rrt_connect.py) · [Serial search](rrt_connect.py) · [SpotWeldCell benchmark](../../../examples/SpotWeldCell/batched_rrt_demo.py)

## Algorithm 2. Batched RRT-Connect

```text
 1  BATCHED-RRT-CONNECT(q_start, q_goal, K, B)
 2      require both start and goal to be collision-free
 3      if the direct edge passes EDGE-VERDICTS
 4          return [q_start, q_goal]
 5      T_s, T_g ← TREE(q_start), TREE(q_goal)
 6      T_active, T_other ← T_s, T_g
 7      remaining ← K

 8      while remaining > 0
 9          n ← min(B, remaining)
10          targets ← SAMPLE(T_other) repeated n times
11          remaining ← remaining − n

12          parents ← NEAREST_NEIGHBORS(T_active, targets)
13          candidates ← distinct (parent, STEER(CONFIGURATION(parent), target, δ))
14                       pairs in target order
15          edges ← nonzero-length edges from parents to candidate endpoints
16          valid ← EDGE-VERDICTS(edges)         # Check before mutating the tree
17          extension_nodes ← empty list
18          for each (parent, endpoint) in candidates
19              if endpoint = CONFIGURATION(parent)
20                  append parent to extension_nodes
21              else if its edge passed validation
22                  append INSERT(T_active, parent, endpoint) to extension_nodes

23          connection ← CONNECT-BATCH(T_active, T_other, DISTINCT(extension_nodes))
24          if connection exists
25              node, meeting_node ← connection
26              return FINISH(T_s, T_active, node, T_other, meeting_node)
27          swap T_active and T_other
28      return FAILURE
```

All targets query the same tree state. The CPU steers from the returned parents, submits the candidate edges together to Algorithm 4, and inserts valid endpoints in proposal order. `DISTINCT` removes duplicate node indices while preserving their order. Algorithm 3 shows how the opposite tree grows toward those nodes in batches. The endpoint checks use zero-length edges.

Nearest-neighbor search defaults to a CPU linear scan. The optional CUDA implementation uses one tiled query per target, with lanes scanning strided subsets of nodes. It reduces squared distances and uses the smallest node index to break ties. The GPU copy of each tree uploads only nodes appended since the previous query. [Batched implementation](batched_rrt_connect.py) · [Warp nearest-neighbor implementation](_warp_nearest.py)

## Algorithm 3. Batched greedy connection

```text
 1  CONNECT-BATCH(A, C, I)
 2      active ← I
 3      while active is nonempty
 4          proposals ← (i, PROPOSE(C, A[i])) for each i in active
 5                      using the same snapshot of C
 6          if any proposed endpoint equals its parent configuration
 7              return the first such (i, parent) in active order

 8          edges ← distinct proposed (parent, endpoint) pairs in proposal order
 9          valid ← EDGE-VERDICTS for edges
10          children ← map each valid edge to its newly inserted node in C

11          next_active ← empty list
12          for (i, parent, endpoint, reached) in proposals
13              child ← children[(parent, endpoint)] if present
14              if child is absent
15                  continue
16              if reached
17                  return i, child
18              append i to next_active
19          active ← next_active
20      return NONE
```

Each wave takes at most one step per active target and inserts all valid distinct edges before processing its results. The following wave searches the updated tree, so a target may continue through a node inserted for another target. With `batch_connect=False`, the batched planner keeps batched extension and uses the serial connection loop for each extension result in order. [Connection implementation](batched_rrt_connect.py)

## Algorithm 4. CUDA edge validation

```text
 1  EDGE-VERDICTS(edges, h, P)
 2      initialize valid[e] ← true for every edge e
 3      for each edge e = (u, v) in input order
 4          m ← ceil(‖v − u‖∞ / h)
 5          emit (e, u)                         # the only sample if m = 0
 6          for j ← 1 to m
 7              emit (e, u + (j / m)(v − u))

 8      consume the emitted records lazily in chunks of at most P
 9      for each chunk
10          pending ← records whose edges are still valid
11          if pending is empty
12              continue
13          hits ← CUDA-CHECK-JOINT-BATCH(pending configurations)
14          for each pending record (e, q) with a collision hit
15              valid[e] ← false
16      return valid in input edge order
```

The SOCS CUDA probe computes forward kinematics from the joint configurations and checks scene pairs by querying triangle mesh BVHs and testing candidate triangle pairs for intersection. The probe returns every colliding pair per pose. The CPU aggregates pose hits into edge verdicts and skips no-longer-needed poses in later chunks. Both planners share this discrete edge validator. [Edge sampling](_joint_edge_planner.py) · [CUDA collision probe](../collision_probe/cuda_probe.py)

## Path assembly and termination

`FINISH` follows both parent chains, orders them from start to goal, and removes the duplicate meeting configuration. By default, it greedily tries to skip to the farthest later waypoint that passes the same edge validator. With `shortcut_path=False`, it returns the first connected path directly. Both implementations raise an error on budget exhaustion. The moving-obstacle benchmark passes a wall-clock deadline to the planner and applies the same deadline to finer path validation. The validator checks the clock before and after each collision batch. [Path assembly](rrt_connect.py) · [Deadline benchmark](../../../examples/SpotWeldCell/moving_obstacle_demo.py)

## Relationship to pRRTC

pRRTC Algorithms 1 and 2 use independent GPU blocks for concurrent sampling and tree growth, with groups of GPU threads checking configurations along an extension. SOCS runs sampling, tree mutation, and the search loop on the CPU. The SOCS CUDA probe handles joint configurations from multiple candidate edges in each pose batch. The optional GPU nearest-neighbor backend uses Warp. SOCS alternates trees once per outer iteration or batch. The pRRTC paper describes selecting the smaller tree in each block. The SOCS target batch size, pose chunk size, and CUDA threads per block are separate parameters. [pRRTC, Section III](https://arxiv.org/html/2503.06757v2#S3)
