# CudaCollisionProbe

`CudaCollisionProbe` is the default SOCS collision checker. CuPy compiles and launches the SOCS CUDA kernels for forward kinematics (FK), relative transforms, and mesh collision queries. [Warp comparison implementation](WARP_COLLISION_PROBE.md)

```python
from socs.collision_probe import create_collision_probe

probe = create_collision_probe(scene, kinematics=model, bvh_bounds="aabb")
hits = probe.check_joint_batch(joint_angle_batch)
```

## Inputs and notation

| Symbol | Meaning |
| --- | --- |
| `scene` | Robot links `L`, obstacles `O`, local triangle meshes `Mᵢ`, obstacle transforms, parent relationships, and explicit exclusions. |
| `Q` | One pose batch. Supply joint angles to `check_joint_batch()` or world transforms for all links to `check_transform_batch()`. |
| `bvh_bounds` | Target node bounds. Choose `aabb` (default), `obb`, `sphere`, or `26-dop`. |
| `P[k], (sₖ,tₖ)` | Collision pair `k` in lexicographic ID order, and the same pair oriented from the smaller triangle count to the larger one. Ties preserve ID order. |
| `t_s, t_s′, t_t` | Source triangle, source triangle expressed in the target frame, and candidate target triangle. |
| `Rᵢ,pᵢ` | World rotation and origin of item `i` for the current pose. Supplied transforms store the world directions of the local axes in the rows of `basis`. |

## Algorithm 1. Build and query the mesh BVHs

```text
 1  CREATE_PROBE(scene, bvh_bounds)
 2      E ← direct parent–child pairs ∪ explicit exclusions
 3      P ← SORT_BY_ID(({ {i,j} : i,j ∈ L, i ≠ j } ∪ { {i,j} : i ∈ L, j ∈ O }) ∖ E)
 4      (sₖ,tₖ) ← SORT_BY_TRIANGLE_COUNT(P[k])                         ∀ k
 5      cache ← ∅

 6  CREATE_MESH_BVHs(P, bvh_bounds)
 7      for i ∈ {tₖ : k indexes P}:
 8          BVHᵢ ← MEDIAN_SPLIT(Mᵢ, bvh_bounds)                         # on CPU
 9      tasks ← { (k,t_s) : t_s ∈ Mₛ, s = sₖ }
10      cache ← COPY_TO_DEVICE(BVH, tasks, mesh vertices)

11  CHECK_TRIANGLES(Q)
12      if |Q| = 0 ∨ |P| = 0: return [∅ for q ∈ Q]
13      if cache = ∅: CREATE_MESH_BVHs(P, bvh_bounds)
14      F(q) ← FK(q) or supplied world transforms                    ∀ q ∈ Q
15      W(q,i) ← WORLD_AABB(local_AABB(Mᵢ), F(q,i))                   # in CUDA
16      C ← {(q,k) : W(q,sₖ) ∩ W(q,tₖ) ≠ ∅}                          # GPU queue
17      R(q,k) ← Rₜᵀ Rₛ                                              ∀ (q,k) ∈ C
18      d(q,k) ← Rₜᵀ(pₛ − pₜ)                                        ∀ (q,k) ∈ C
19      H(q,k) ← 0                                                   ∀ (q,k)
20      parallel for (q,k) ∈ C, t_s ∈ Mₛₖ:                           # in CUDA
21          t_s′ ← { R(q,k)v + d(q,k) : v ∈ t_s }
22          B ← ∏ⱼ [min(vⱼ : v ∈ t_s′) − ε, max(vⱼ : v ∈ t_s′) + ε]
23          n ← root(BVHₜ)
24          while n < end(BVHₜ):
25              if ¬OVERLAP(B, bound(n), bvh_bounds):
26                  n ← escape(n)
27                  continue
28              if n is a leaf ∧ TRI_INTERSECT(t_s′, t_t(n)):
29                  ATOMIC_SET(H(q,k), 1)
30                  break
31              n ← n + 1
32      return [{ P[k] : H(q,k) = 1 } for q ∈ Q]
```

Line 8 splits triangles at the median centroid along the axis with the widest centroid spread. Every leaf holds one triangle. Nodes are stored in preorder, so `escape(n)` jumps to the first node after the subtree without a traversal stack. The same split and traversal order apply to all four bounds. The cache is built on the first nonempty query with candidate pairs. Rigid pose changes keep those local trees unchanged. [Host tree builder](_mesh_bvh.py) · [Probe](cuda_probe.py)

With joint-angle input, CUDA computes the world transforms on line 14. Supplied world transforms are uploaded directly. CUDA tests one world AABB overlap per eligible flat pair and computes relative transforms for surviving pairs. The query AABB padding is `ε = 10⁻⁷`. Each task can stop its traversal after confirming its pair. Line 32 returns every recorded pair for each pose. [CUDA kernels](_mesh_bvh.cu)

## Algorithm 2. Target node overlap tests

The source box `B` is always an AABB in the target mesh's local frame. Let `c,h` be its center and half extents, and `C,H` the node box center and half extents. For an OBB, the columns of `U` are its local axes. `eⱼ` are the three coordinate axes, `|v|` denotes componentwise absolute value, and `·` denotes a dot product.

```text
 1  OVERLAP(B, node, bvh_bounds)
 2      if bvh_bounds = aabb:
 3          return ∀ j: |cⱼ − Cⱼ| ≤ hⱼ + Hⱼ

 4      if bvh_bounds = obb:
 5          A ← {eⱼ} ∪ {Uⱼ} ∪ {eᵢ × Uⱼ}
 6          return ∀ a ∈ A: |a · (C − c)| ≤ |a| · h + |Uᵀa| · H + ε

 7      if bvh_bounds = sphere:
 8          v ← max(|c − C| − h, 0)
 9          return v · v ≤ r²

10      if bvh_bounds = 26-dop:
11          for a ∈ D:
12              q_min, q_max ← a · c − |a| · h, a · c + |a| · h
13              if q_max < lₐ ∨ uₐ < q_min: return false
14          return true
```

| Bounds | Node fit and overlap test |
| --- | --- |
| AABB | Coordinate-wise vertex min/max. Line 3 compares three intervals. |
| OBB | Axes from the eigenvectors of the node vertices' covariance. Extents come from projection onto those axes. Lines 5–6 use up to 15 separating-axis tests. |
| Sphere | Center `C` from the node AABB. Radius `r` encloses its vertices. Lines 8–9 compare the squared distance from the sphere center to the nearest point on the query AABB with `r²`. |
| 26-DOP | `D` contains 13 fixed unit directions. Each stores the padded node projection interval `[lₐ,uₐ]`. Lines 11–13 reject on the first disjoint interval. CUDA computes the query intervals once per source triangle and reuses them during traversal. |

An overlapping node supplies candidates. The final collision decision in Algorithm 1, line 28 uses the same SOCS triangle–triangle separating-axis test for every bound. The probe checks discrete poses and reports triangle-surface intersections. [Kernel implementation](_mesh_bvh.cu) · [Benchmark and reproduction commands](BENCHMARKS.md#직접-cuda와-warp-비교)

## Articulated robot hierarchy

`ArticulatedBVHCollisionProbe` adds a CUDA broad phase above the local triangle AABB trees. Each robot has a synthetic root and one node per collision link. Each link node stores its own world AABB and a separate subtree AABB. The subtree AABB encloses the link and its children's subtree AABBs.

For a batch of poses, CUDA computes the world AABBs and refits one hierarchy per pose and robot. The traversal compares robot roots and obstacle bounds, skips disjoint subtrees, and tests each surviving link's own AABB. It preserves adjacent-link and scene exclusions. The traversal appends surviving pose–pair IDs to a GPU queue. The next kernel computes relative transforms only for queued pairs. A bounded CUDA grid reads the queue length on the GPU and runs the same triangle code as `CudaCollisionProbe`. Both implementations reuse the local triangle trees. [Articulated probe](articulated_bvh_probe.py) · [CUDA kernels](_mesh_bvh.cu)

```python
from socs.collision_probe import ArticulatedBVHCollisionProbe

probe = ArticulatedBVHCollisionProbe(scene, kinematics=model)
hits = probe.check_joint_batch(joint_angle_batch)
```

The comparison uses AABBs on both paths and the same five poses in each of the four layouts below. Both probes share world AABB generation, the candidate queue, relative transforms, and the triangle kernel. The flat probe tests each eligible pair directly. The articulated probe refits and traverses robot subtrees. Timing includes FK, transforms, broad phase, narrow phase, and result retrieval after warm-up. [Comparison script](../../../examples/SpotWeldCell/benchmark_articulated_bvh.py) · [Benchmark results](../../../examples/SpotWeldCell/articulated_bvh_benchmark_results.json)

```powershell
python -m examples.SpotWeldCell.benchmark_articulated_bvh --rounds 15 --output examples/SpotWeldCell/articulated_bvh_benchmark_results.json
```

Use CUDA events to time link AABB updates, hierarchy refit, candidate filtering, relative transforms, and triangle queries in separate profiling trials. The recorded kernel durations exclude FK, buffer setup, and host result retrieval. Candidate filtering includes the GPU queue writes. [Stage timing results](../../../examples/SpotWeldCell/articulated_bvh_stage_results.json)

```powershell
python -m examples.SpotWeldCell.benchmark_articulated_bvh --profile-stages --rounds 30 --output examples/SpotWeldCell/articulated_bvh_stage_results.json
```

## CUDA layout benchmark

### Layouts

#### ABB, 1 arm

Two Bunnies and two Dragons at 1.5× their initial scale.

![Figure 5. ABB, 1 arm collision benchmark layout](../../../examples/SpotWeldCell/assets/layout_previews/abb-1.png)

**Figure 5. One ABB with two Bunnies and two Dragons.**

#### Panda, 1 arm

Two Bunnies and two Dragons at 2.5× their initial scale.

![Figure 6. Panda, 1 arm collision benchmark layout](../../../examples/SpotWeldCell/assets/layout_previews/panda-1.png)

**Figure 6. One Panda with two Bunnies and two Dragons.**

#### ABB, 10 arms

Two rows of five arms on a 0.64 m × 0.78 m base pitch, with no obstacle meshes.

![Figure 7. ABB, 10 arms collision benchmark layout](../../../examples/SpotWeldCell/assets/layout_previews/abb-10.png)

**Figure 7. Ten ABB arms.**

#### Panda, 10 arms

Two rows of five arms on a 0.68 m × 0.88 m base pitch, with no obstacle meshes.

![Figure 8. Panda, 10 arms collision benchmark layout](../../../examples/SpotWeldCell/assets/layout_previews/panda-10.png)

**Figure 8. Ten Panda arms.**

### Results

The table uses the recorded full collision-pair results from an RTX 5080 Laptop GPU. Each time is the median of 15 runs of the same five-pose batch. Timing includes GPU FK and retrieval of collision pairs. BVH construction is outside the measured interval.

Each cell gives milliseconds and the ratio to the fastest bound in that row.

| Layout | AABB | OBB | Sphere | 26-DOP | Colliding poses | Returned pairs |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| ABB, 1 arm | **0.748 ms (1.000×)** | 1.982 ms (2.648×) | 0.974 ms (1.301×) | 2.546 ms (3.403×) | 5/5 | 15 |
| Panda, 1 arm | **1.510 ms (1.000×)** | 4.013 ms (2.658×) | 1.733 ms (1.148×) | 5.412 ms (3.585×) | 4/5 | 17 |
| ABB, 10 arms | 2.325 ms (1.246×) | **1.865 ms (1.000×)** | 2.258 ms (1.210×) | 2.551 ms (1.368×) | 0/5 | 0 |
| Panda, 10 arms | **0.607 ms (1.000×)** | 0.653 ms (1.076×) | 0.609 ms (1.003×) | 0.690 ms (1.136×) | 3/5 | 8 |

All four bounds reported the same collision pairs at each pose in these layouts. Returned pairs are summed across the five poses.

[Recorded measurements (CSV)](../../../examples/SpotWeldCell/cuda_layout_benchmark_results.csv) · [Per-run data and collision pairs (JSON)](../../../examples/SpotWeldCell/cuda_layout_benchmark_results.json) · [Current benchmark script](../../../examples/SpotWeldCell/benchmark_cuda_layouts.py)
