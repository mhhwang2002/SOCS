# SOCS RRT-Connect

SOCS grows two trees in joint configuration space, one rooted at the start and the other at the goal. An extension takes one bounded step toward a sample. A connection repeats that step in the opposite tree until the trees meet or collision blocks further progress. The serial implementation processes one target at a time. The batched implementation validates candidate edges from several targets in the same Warp query.

## Inputs and notation

| Symbol | Meaning |
| --- | --- |
| `q_start, q_goal ∈ ℝᴰ` | Start and goal joint configurations in radians. For multiple robots, concatenate their joint vectors in kinematic model order. |
| `Q` | Box of joint limits used for uniform sampling. |
| `δ` | Maximum extension length under Euclidean joint-space distance. Both planners default to 0.30 rad. |
| `K` | Budget for sampled extension targets. Both planners default to 2,500. Greedy connection steps do not consume this budget. |
| `B` | Maximum extension targets per round. The batched planner defaults to 32. |
| `h, P` | Maximum per-joint spacing between collision samples and maximum pose samples per query chunk. Batched defaults are 0.025 rad and 1,024 poses. |
| `T_s, T_g` | Start and goal trees. A node stores a configuration and its parent index. |

For a target `r`, `PROPOSE(T, r)` finds the node `p` nearest to `r` by Euclidean distance. It returns `(p, r, true)` if the distance is at most `δ`. Otherwise it returns `(p, T[p] + δ(r − T[p]) / ‖r − T[p]‖₂, false)`. The Boolean indicates whether the proposed endpoint reaches the target, subject to edge validation.

`SAMPLE(T_other)` chooses the opposite tree root with probability 0.12. If that choice falls through and guides are available, it chooses a uniformly random guide with conditional probability 0.55. Otherwise it calls the optional custom sampler and uses a uniform sample in `Q` if the sampler is absent or returns no target.

## Algorithm 1. Serial RRT-Connect

```text
SERIAL-RRT-CONNECT(q_start, q_goal, K, EDGE-FREE)
    require EDGE-FREE(q_start, q_start) and EDGE-FREE(q_goal, q_goal)
    if EDGE-FREE(q_start, q_goal)
        return [q_start, q_goal]
    T_s ← TREE(q_start)
    T_g ← TREE(q_goal)
    A, C ← T_s, T_g
    repeat K times
        i, _ ← EXTEND(A, SAMPLE(C), EDGE-FREE)
        if i exists
            repeat
                j, reached ← EXTEND(C, A[i], EDGE-FREE)
                if j does not exist
                    break
                if reached
                    return FINISH(T_s, A, i, C, j)
        swap A and C
    return FAILURE

EXTEND(T, r, EDGE-FREE)
    p, q, reached ← PROPOSE(T, r)
    if T[p] = q
        return p, true
    if not EDGE-FREE(T[p], q)
        return NONE, false
    return INSERT(T, parent=p, configuration=q), reached
```

Every call to `EXTEND` searches the current tree, including each successive step of a connection. The serial planner receives the edge validator as a callback. In the SpotWeldCell comparison that callback submits one edge at a time, with the poses along that edge checked in Warp. [Serial implementation](rrt_connect.py) · [SpotWeldCell benchmark](../../../examples/SpotWeldCell/batched_rrt_demo.py)

## Algorithm 2. Batched RRT-Connect

```text
BATCHED-RRT-CONNECT(q_start, q_goal, K, B)
    require both endpoint configurations to pass EDGE-VERDICTS
    if EDGE-VERDICTS([(q_start, q_goal)])[0]
        return [q_start, q_goal]
    T_s ← TREE(q_start)
    T_g ← TREE(q_goal)
    A, C ← T_s, T_g
    remaining ← K
    while remaining > 0
        n ← min(B, remaining)
        targets ← n calls to SAMPLE(C)
        remaining ← remaining − n
        I ← EXTEND-BATCH(A, targets)
        connection ← CONNECT-BATCH(A, C, I)
        if connection exists
            i, j ← connection
            return FINISH(T_s, A, i, C, j)
        swap A and C
    return FAILURE

EXTEND-BATCH(T, targets)
    proposals ← PROPOSE for all targets using the same snapshot of T
    candidates ← distinct (parent, endpoint) pairs in proposal order
    valid ← EDGE-VERDICTS for candidates with a nonzero-length edge
    I ← empty list
    for (p, q) in candidates
        if T[p] = q
            append p to I
        else if (p, q) passed validation
            append INSERT(T, parent=p, configuration=q) to I
    return distinct indices from I in order
```

The CPU creates proposals and inserts accepted nodes after validation. Nearest-neighbor search defaults to a CPU linear scan. The optional CUDA implementation uses one tiled query per target, with lanes scanning strided subsets of nodes. It reduces squared distances and uses the smallest node index to break ties. The GPU copy of each tree uploads only nodes appended since the previous query. [Batched implementation](batched_rrt_connect.py) · [Warp nearest-neighbor implementation](_warp_nearest.py)

## Algorithm 3. Batched greedy connection

```text
CONNECT-BATCH(A, C, I)
    active ← I
    while active is nonempty
        proposals ← (i, PROPOSE(C, A[i])) for each i in active
                    using the same snapshot of C
        if any proposed endpoint equals its parent configuration
            return the first such (i, parent) in active order

        edges ← distinct proposed (parent, endpoint) pairs in proposal order
        valid ← EDGE-VERDICTS for edges
        children ← map each valid edge to its newly inserted node in C

        next_active ← empty list
        for (i, parent, endpoint, reached) in proposals
            child ← children[(parent, endpoint)] if present
            if child is absent
                continue
            if reached
                return i, child
            append i to next_active
        active ← next_active
    return NONE
```

Each wave takes at most one step per active target and inserts all valid distinct edges before processing its results. The following wave searches the updated tree, so a target may continue through a node inserted for another target. With `batch_connect=False`, the batched planner keeps batched extension and uses the serial connection loop for each extension result in order. [Connection implementation](batched_rrt_connect.py)

## Algorithm 4. Warp edge validation

```text
EDGE-VERDICTS(edges, h, P, mode)
    initialize valid[e] ← true for every edge e
    for each edge e = (u, v) in input order
        m ← ceil(‖v − u‖∞ / h)
        emit (e, u)                         # the only sample if m = 0
        for j ← 1 to m
            emit (e, u + (j / m)(v − u))

    consume the emitted records lazily in chunks of at most P
    for each chunk
        pending ← records whose edges are still valid
        if pending is empty
            continue
        hits ← WARP-CHECK-JOINT-BATCH(pending configurations,
                                     mode, first_detection)
        for each pending record (e, q) with a collision hit
            valid[e] ← false
    return valid in input edge order
```

Warp computes forward kinematics from the joint configurations and checks scene pairs using triangle meshes by default or leaf bounding volumes when configured. `first_detection` requests one reported collision pair per pose. The CPU aggregates pose hits into edge verdicts and skips no-longer-needed poses in later chunks. Validation is discrete and establishes collision freedom at the sampled configurations. [Edge sampling](batched_rrt_connect.py) · [Warp collision probe](../collision_probe/warp_probe.py)

## Path assembly and termination

`FINISH` follows both parent chains, orders them from start to goal, and removes the duplicate meeting configuration. By default, it greedily tries to skip to the farthest later waypoint that passes the same edge validator. With `shortcut_path=False`, it returns the first connected path directly. Both implementations raise an error on budget exhaustion. The moving-obstacle benchmark adds its wall-clock cutoff through the collision probe and checks the returned path at finer resolution before accepting it. [Path assembly](rrt_connect.py) · [Deadline benchmark](../../../examples/SpotWeldCell/moving_obstacle_demo.py)

## Relationship to pRRTC

pRRTC Algorithms 1 and 2 use independent GPU blocks for concurrent sampling and tree growth, with groups of GPU threads checking configurations along an extension. SOCS runs sampling, tree mutation, and the search loop on the CPU. Warp handles joint configurations from multiple candidate edges in each pose batch, plus nearest-neighbor queries when that backend is enabled. SOCS alternates trees once per outer iteration or batch. The pRRTC paper describes selecting the smaller tree in each block. The SOCS target batch size, pose chunk size, and CUDA threads per block are separate parameters. [pRRTC, Section III](https://arxiv.org/html/2503.06757v2#S3)
