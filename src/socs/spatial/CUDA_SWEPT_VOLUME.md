# CUDA swept volume for articulated motion

SOCS uses a **Swept Volume Hierarchy (SVH)** for swept-volume intersection. Its internal nodes are AABBs and its leaves are 26-DOP bounds of individual links over individual motion segments. For pose-wise triangle intersection, SOCS uses a **mesh Bounding Volume Hierarchy (mesh BVH)** with AABB internal bounds and mesh triangles at its leaves. [Mesh collision algorithm](../collision_probe/CUDA_COLLISION_PROBE.md)

## CUDA SVH objects

- **`CudaSweptVolume`** takes a kinematic model and local link boxes. Its `compute(path)` method returns GPU projection intervals for each link and motion segment. Select `bounds="26-dop"` when constructing it for SVH queries. [Swept volume construction](cuda_swept_volume.py)
- **`CudaSweptBVH`** implements SVH construction and traversal. Its `build(intervals)` method constructs a tree with AABB internal nodes. Its `query(left, right)` method tests two trees for intersection on CUDA. [SVH construction and queries](cuda_swept_bvh.py)
- **`SweptBVH`** is the tree data returned by `build()`. It holds the original swept-part intervals, the node AABBs, the sorted leaf order, and the starting index of the leaves in the tree array. [Tree data](cuda_swept_bvh.py)
- **`SweptBVHIntersection`** is the result returned by `query()`. It contains the Boolean verdict `intersects`, the number of visited node pairs `node_pairs`, and the number of leaf pairs that passed the AABB filter `leaf_pairs`. [Query result](cuda_swept_bvh.py)

Compute the intervals for each path with `CudaSweptVolume.compute()`, build each `SweptBVH` with `CudaSweptBVH.build()`, and pass both trees to `CudaSweptBVH.query()`. A built tree can be reused while its swept bounds stay valid.

## PathPlanner and TrafficManager integration design

The PathPlanner and TrafficManager form a pair and use the same mode.

| Mode | PathPlanner | TrafficManager |
| --- | --- | --- |
| Timed | Plans paths with explicit timing and validates the corresponding occupancy. | Uses the command's execution schedule and occupancy to decide admission. |
| Untimed | Uses the SVH to check swept volumes of candidate motion segments. | Uses the SVH to compare a requested motion against active commands and parked robots. Reuses command hierarchies across admission checks. |

The Untimed pair uses the SVH with AABB internal nodes and 26-DOP leaves. This table defines the integration design. Current CUDA SVH call sites are benchmarks and tests.

The algorithm represents the swept volume (SV) as a union of conservative boxes, one per link and joint-space segment. The default is a world-frame AABB. It bounds the space occupied by a link throughout that segment and can serve as a leaf bound in an SV BVH.

## Inputs and notation

**Table 1. Inputs and notation**

| Symbol | Meaning |
| --- | --- |
| \(q_s,q_t\in\mathbb{R}^D\) | Start and target configurations. |
| \(Q=(q_1,\ldots,q_N)\) | Ordered intermediate configurations. Define \(q_0=q_s\) and \(q_{N+1}=q_t\). |
| \(F_\ell(q)=(R_\ell(q),p_\ell(q))\) | World rotation and origin of link \(\ell\) from forward kinematics. |
| \(c_\ell,U_\ell,h_\ell\) | Center, orthonormal axes, and half extents of a fixed local OBB containing link \(\ell\). A local AABB uses \(U_\ell=I\). |
| \(J_\ell\) | Revolute joints on the kinematic path to link \(\ell\). |
| \(\mathcal D\) | Unit world directions. Use the three coordinate axes for AABB or the 13 fixed directions for 26-DOP. |

Between consecutive samples, assume linear joint interpolation:

\[
q_i(u)=(1-u)q_i+u q_{i+1},\qquad 0\le u\le 1,\quad i=0,\ldots,N.
\tag{1}
\]

The padding below assumes a rigid link and a chain of revolute joints. Joint angles are supplied along the intended interpolation branch. The formulas also accept \(N=0\), which produces one segment.

## Projection and interpolation bound

For a unit direction \(d\), the transformed local OBB projects at sample \(q_k\) to \([m_{\ell k d}-r_{\ell k d},m_{\ell k d}+r_{\ell k d}]\), where

\[
\begin{aligned}
m_{\ell k d}&=d^\mathsf T(p_\ell(q_k)+R_\ell(q_k)c_\ell),\\
r_{\ell k d}&=\sum_{a=1}^{3}h_{\ell a}\left|d^\mathsf T R_\ell(q_k)U_\ell[:,a]\right|.
\end{aligned}
\tag{2}
\]

**Why use a local OBB?** **A box fitted once in the link frame lets CUDA update the world AABB or 26-DOP by projecting the transformed center and three half-axes. The work per projection direction is constant, independent of the number of mesh vertices. The same formula works for a local AABB by setting \(U_\ell=I\), as in the ABB and Panda benchmarks.**

Let \(\rho_\ell\) be the sum of the lengths of the fixed translation vectors on the kinematic path plus the maximum norm of a local OBB corner. This is a configuration-independent bound based on the chain's offsets. Let

\[
\theta_{\ell i}=\sum_{j\in J_\ell}|q_{i+1,j}-q_{i,j}|,\qquad
b_{\ell i}=\frac{\rho_\ell\,\theta_{\ell i}^{\,2}}{8}.
\tag{3}
\]

For any point of the local box, its world trajectory is a sum of rotated offsets and a rotated local point. For each term, differentiating the product of joint rotations twice bounds its second derivative in \(u\) by the term's vector length times \(\theta_{\ell i}^2\). The deviation from the straight chord between endpoint positions is therefore at most \(b_{\ell i}\) in any unit direction. The segment projection bounds are

\[
\begin{aligned}
L_{\ell i d}&=\min_{k\in\{i,i+1\}}(m_{\ell k d}-r_{\ell k d})-b_{\ell i},\\
H_{\ell i d}&=\max_{k\in\{i,i+1\}}(m_{\ell k d}+r_{\ell k d})+b_{\ell i}.
\end{aligned}
\tag{4}
\]

For AABBs the interval product is \(B_{\ell i}=\prod_{d\in\mathcal D}[L_{\ell i d},H_{\ell i d}]\). For other direction sets it is the intersection of slabs \(B_{\ell i}=\bigcap_{d\in\mathcal D}\{x:L_{\ell i d}\le d^\mathsf T x\le H_{\ell i d}\}\). The robot SV enclosure is \(\widehat{\mathrm{SV}}=\bigcup_\ell\bigcup_{i=0}^N B_{\ell i}\).

## Algorithm 1. CUDA sweep construction

~~~text
01  CUDA_SWEEP(q_s, Q, q_t, local_boxes, kinematics, D)
02      P ← (q_s, Q, q_t)
03      parallel for k ∈ {0,…,N+1}:                 # CUDA FK
04          (R[k,ℓ], p[k,ℓ]) ← FK(P[k])             ∀ ℓ
05      parallel for (k,ℓ,d) ∈ {0,…,N+1} × links × D:
06          (m,r) ← PROJECT_OBB(R[k,ℓ], p[k,ℓ], local_boxes[ℓ], d)
07          A[k,ℓ,d] ← (m−r, m+r)
08      parallel for (i,ℓ) ∈ {0,…,N} × links:
09          θ ← Σ_{j∈Jℓ} |P[i+1,j] − P[i,j]|
10          b ← ρ[ℓ] θ² / 8
11          for d ∈ D:
12              L[i,ℓ,d] ← min(A[i,ℓ,d].lo, A[i+1,ℓ,d].lo) − b
13              H[i,ℓ,d] ← max(A[i,ℓ,d].hi, A[i+1,ℓ,d].hi) + b
14      return (L,H)
~~~

FK runs independently for each pose, with parents evaluated before their children within the pose. The projection kernel evaluates each endpoint once, even when two neighboring segments use it. The segment kernel computes the interpolation margin once per link and segment and reuses it for every direction. A CUDA implementation should account for floating-point error by expanding the output bounds outward, including error from the FK and projection, before storing them.

With \(L\) links and \(K=|\mathcal D|\), the projection stage and the output size are \(O((N+1)LK)\). The joint travel sum adds \(O((N+1)\sum_\ell |J_\ell|)\) work as written. A separate GPU reduction can produce a coarser whole-motion AABB per link by taking the minimum lower bound and maximum upper bound over segments. The segment bounds preserve more spatial detail for BVH traversal.

The existing CPU sweeper uses endpoint OBB projections and a chord-deviation margin. The algorithm above specifies a CUDA sweep construction. [CPU sweeper](../../../examples/SpotWeldCell/WeldSweptGeometry.py) · [26-DOP direction set](polyhedral_sweep.py) · [Existing CUDA FK](../collision_probe/_mesh_bvh.cu)

## Python interface

```python
from socs.spatial.cuda_swept_volume import CudaSweptVolume

sweeper = CudaSweptVolume(model, local_boxes)
intervals = sweeper.compute([q_start, *intermediate_poses, q_goal])
```

`local_boxes` maps kinematic frame names to local `AABB` or `OBB` objects. Pass `bounds="26-dop"` to use all 13 directions. The returned CuPy array has shape `(segments, links, directions, 2)` with lower and upper limits in its last dimension. Link and direction order are available as `sweeper.links` and `sweeper.directions`. [Implementation](cuda_swept_volume.py)

## Five-pose benchmark

Both options use the same ordered path for each robot. Each path contains five poses including both endpoints, for a total of four segments. These SpotWeldCell paths vary the base joint only. Link bounds come from the original local mesh vertices. Medians cover 100 warm runs on an RTX 5080 Laptop GPU, including data upload, CUDA FK, sweep construction, and copying the result back to the CPU. Initialization and the separate containment checks are outside the timed run.

**Table 2. CUDA swept-volume computation time for five poses**

| Robot | Swept parts | AABB | 26-DOP |
| --- | ---: | ---: | ---: |
| ABB IRB 120 | 7 | 0.101 ms | 0.104 ms |
| Franka Panda | 11 | 0.137 ms | 0.143 ms |

Both options produced matching world-axis intervals and enclosed all local box corners at 101 independently evaluated CPU FK samples per segment. [Raw results](../../../examples/SpotWeldCell/cuda_swept_volume_results.json)

```powershell
python -m examples.SpotWeldCell.benchmark_cuda_swept_volume --rounds 100 --output examples/SpotWeldCell/cuda_swept_volume_results.json
```

## Algorithm 2. Build a CUDA BVH for a swept volume

Let \(M\) be the number of swept parts in the SV. A leaf \(i=(\ell,s)\) represents the bounds of link \(\ell\) over path segment \(s\). It stores the part ID, its bound type, and the intervals from Algorithm 1. The first three directions are the world axes in both formats, so every leaf has an AABB:

\[
A_i=\prod_{a\in\{x,y,z\}}[L_{ia},H_{ia}],
\qquad
c_i=\tfrac12(L_i^{xyz}+H_i^{xyz}).
\tag{5}
\]

For internal node \(v\) with children \(u,w\), compute its AABB by componentwise union:

\[
L_v=\min(L_u,L_w),\qquad H_v=\max(H_u,H_w).
\tag{6}
\]

Sort the leaves by the Morton code of their AABB centers. Store them in a heap padded to the next power of two. A padded leaf has empty intervals, the identity for AABB union. Each level reads bounds already computed by the previous CUDA launch. The leaf's original intervals remain accessible through its part ID.

~~~text
01  BUILD_SV_BVH(parts)
02      if |parts| = 0: return EMPTY
03      parallel for i ∈ parts:
04          A[i] ← product of the three world-axis intervals of i
05          c[i] ← (lower(A[i]) + upper(A[i])) / 2
06      G ← COMPONENTWISE_MIN_MAX(c)                        # CUDA reduction
07      parallel for i ∈ parts:
08          key[i] ← (MORTON_CODE(NORMALIZE(c[i], G)), i)
09      leaves ← SORT_BY_KEY(key, leaf_ids)                  # CUDA sort
10      B ← next power of two ≥ |leaves|
11      A[B : 2B] ← sorted leaf AABBs, padded with EMPTY
12      for base ∈ (B/2, B/4, …, 1):
13          parallel for v ∈ {base,…,2base−1}:
14              u,w ← 2v, 2v+1
15              A[v] ← (min(L[u],L[w]), max(H[u],H[w]))
16      return root index 1
~~~

A zero-width coordinate in the center bounds \(G\) maps to coordinate zero for the Morton code. The part ID breaks Morton ties. The padded heap uses \(O(M)\) space, and the merge does \(O(M)\) work after sorting.

## Algorithm 3. Traverse two swept-volume BVHs in CUDA

For any node pair \((u,v)\), its AABBs overlap when

\[
\forall a\in\{x,y,z\}:\quad L_{ua}\le H_{va}\ \land\ L_{va}\le H_{ua}.
\tag{7}
\]

When the AABBs overlap and at least one node is internal, split one internal node. If both are internal, split the node with the larger AABB surface area. For extents \((e_x,e_y,e_z)=H-L\), use \(2(e_xe_y+e_ye_z+e_ze_x)\). Splitting \(u\) replaces \((u,v)\) with \((u_\mathrm{left},v)\) and \((u_\mathrm{right},v)\). Adjacent CUDA stages use a prefix sum of the per-pair output counts to write the next frontier without collisions in the output buffer.

~~~text
01  INTERSECT_SV_BVHS(root_A, root_B)
02      if either root is EMPTY: return false
03      frontier ← [(root_A, root_B)]
04      hit ← false
05      while |frontier| > 0:
06          parallel for j ∈ {0,…,|frontier|−1}:
07              (u,v) ← frontier[j]
08              count[j] ← 0
09              if AABB_OVERLAP(u,v):
10                  if u and v are leaves:
11                      if INTERSECT_LEAVES(u,v): ATOMIC_SET(hit, true)
12                  else:
13                      children[j] ← NONEMPTY_PAIRS(SPLIT_ONE_INTERNAL_NODE(u,v))
14                      count[j] ← |children[j]|
15          if hit: return true
16          offsets, size ← EXCLUSIVE_SCAN_AND_TOTAL(count)  # CUDA
17          allocate or reuse next frontier with size entries
18          parallel for j ∈ {0,…,|frontier|−1}:
19              next[offsets[j] : offsets[j]+count[j]] ← children[j]
20          frontier ← next
21      return false
~~~

Each frontier entry is a node pair. A CUDA launch tests the entries in parallel and writes the next frontier in a separate buffer. In this level-by-level schedule the host can read the hit flag and output size between waves. A batched implementation can queue entries from multiple independent SV queries with their query IDs. The worst case still reaches \(M_A M_B\) leaf pairs if pruning cannot separate their subtrees.

## Algorithm 4. Intersect swept-part leaves

If both leaves are AABBs, their overlap was already established on Algorithm 3, line 9. If either is a 26-DOP, use the two leaves' direction sets and merge their interval constraints. For a direction \(d\) shared by both leaves, take

\[
l_d=\max(L_{ud},L_{vd}),\qquad h_d=\min(H_{ud},H_{vd}).
\tag{8}
\]

For a direction used by only one leaf, keep that leaf's interval. If \(l_d>h_d\) for any \(d\), the leaves are disjoint. Otherwise the intersection is the feasibility set

\[
P=\{x\in\mathbb R^3 : l_d\le d^\mathsf T x\le h_d\ \text{for all }d\}.
\tag{9}
\]

Overlapping projection intervals pass a fast filter. The feasibility test below gives the final result for the represented bounds. Express the slabs as half-spaces \(a_j^\mathsf T x\le b_j\), one per lower or upper plane. For each linearly independent triple of plane normals, form

\[
A_T=
\begin{bmatrix}a_j^\mathsf T\\a_k^\mathsf T\\a_m^\mathsf T\end{bmatrix},
\qquad
x_T=A_T^{-1}(b_j,b_k,b_m)^\mathsf T.
\tag{10}
\]

The common region is bounded by the three world-axis intervals. A nonempty bounded polyhedron has a vertex, so in exact arithmetic the test succeeds if at least one \(x_T\) satisfies all half-spaces. The directions are fixed, allowing the independent triples and their inverse matrices to be precomputed. The implementation should use FP64 and a scale-aware outward tolerance for the feasibility inequalities.

~~~text
01  INTERSECT_LEAVES(u,v)                                  # AABBs overlap
02      if both leaves are AABBs: return true
03      (l,h) ← MERGE_DIRECTION_INTERVALS(u,v)
04      if ∃ d : l[d] > h[d]: return false
05      b ← (h[d], −l[d]) for each d in plane order
06      for T ∈ PRECOMPUTED_INDEPENDENT_TRIPLES:
07          x ← inverse[T] · b[T]
08          if ∀ j : a[j] · x ≤ b[j]: return true
09      return false
~~~

The implementation assigns one CUDA thread per frontier pair. When a 26-DOP leaf pair reaches the feasibility test, its thread evaluates the precomputed triples. [CUDA kernels](_swept_bvh.cu)

## CUDA SV BVH benchmark

```python
from socs.spatial.cuda_swept_bvh import CudaSweptBVH

engine = CudaSweptBVH()
left = engine.build(left_intervals)
right = engine.build(right_intervals)
result = engine.query(left, right)
```

The benchmark compares each Table 2 sweep with a translated copy. The overlap case translates the copy by 10 mm along X and Y. The clear case uses a translation that preserves root overlap while separating all leaf AABBs. Timings are medians over 50 warm runs. Build time is for both trees and excludes SV generation. Query time includes host synchronization between CUDA frontier waves. The pair counts are measured per query and agree between the two leaf formats in these cases.

**Table 3. CUDA SV BVH build and intersection time**

| Robot | Case | Node / leaf pairs visited | AABB build / query (ms) | 26-DOP build / query (ms) |
| --- | --- | ---: | ---: | ---: |
| ABB IRB 120 | Overlap | 1,598 / 784 | 0.329 / 1.274 | 0.334 / 1.893 |
| ABB IRB 120 | Clear with root overlap | 17 / 0 | 0.310 / 1.038 | 0.311 / 1.042 |
| Franka Panda | Overlap | 3,954 / 1,936 | 0.938 / 3.438 | 0.943 / 3.976 |
| Franka Panda | Clear with root overlap | 37 / 0 | 0.963 / 3.544 | 0.963 / 3.538 |

```powershell
python -m examples.SpotWeldCell.benchmark_cuda_swept_bvh --rounds 50 --output examples/SpotWeldCell/cuda_swept_bvh_results.json
```

[Raw measurements](../../../examples/SpotWeldCell/cuda_swept_bvh_results.json)

## Mesh-based swept-volume reference

The mesh reference uses each link's original triangles. For each refined interval it maps a triangle prism in parameter space to three tetrahedra whose vertices are the triangle's six transformed endpoint vertices. The three tetrahedra are retained as indexed cells. Adjacent source triangles use the same ordering along a shared edge.

Let \(D_\ell\) be the largest edge length of any triangle in link \(\ell\). Let \(\rho_\ell\) now bound the sum of the kinematic offsets and the largest norm of an actual mesh vertex. For a refined segment with summed joint travel \(\theta_{\ell i}\), the Hausdorff error bound for the swept surface and its cells is

\[
E_{\ell i}=\frac{\rho_\ell\theta_{\ell i}^{\,2}}8+
             \frac{D_\ell\theta_{\ell i}}4+\varepsilon_\ell.
\tag{11}
\]

The first term is the chord-deviation bound from Algorithm 1. For a point in a prism simplex at progress \(u\), let \(a,b\) be the two local barycentric points represented by its endpoint weights. The difference between the affine cell interpolation and the chord of the corresponding point on the triangle is \(u(1-u)(R_1-R_0)(b-a)\). Its norm is bounded by \(D_\ell\theta_{\ell i}/4\). Every point in the swept triangle and every point in its cell image has a corresponding point under this parameterization. The implementation adds a small floating-point margin \(\varepsilon_\ell\).

~~~text
01  CUDA_MESH_SWEEP(path, link_meshes, tolerance)
02      for each input segment i:
03          for each link ℓ:
04              solve for smallest n ≥ 1 with E(θ[ℓ,i]/n) ≤ tolerance
05          n[i] ← maximum required count over all links
06      refined_path ← SUBDIVIDE(path, n)
07      parallel for each pose k in refined_path: FK(refined_path[k])  # CUDA
08      parallel for each pose k and mesh vertex v of link ℓ:         # CUDA
09          X[k,ℓ,v] ← R[k,ℓ]v + p[k,ℓ]
10      return indexed endpoint vertices, triangle indices, deviations
~~~

`CudaMeshSweptVolume.compute(path, tolerance=0.005)` stores the vertex snapshots on the GPU. `sweep.links[name].tetrahedra(segment)` generates the cells for one refined segment. The output describes a swept-surface approximation as a collection of cells. Use the per-cell deviation to bound the surface sweep. Producing a single merged solid boundary or intersecting two arbitrary moving mesh sweeps is outside this implementation. [CUDA mesh sweep](cuda_mesh_swept_volume.py)

### Box-probe comparison

Each stationary 40 mm cube is also an SV. The benchmark chooses cubes near sampled mesh vertices and in regions admitted or rejected by the two coarse filters. All cubes start outside the per-link initial mesh AABBs. Both broad-phase verdicts are obtained with the SV BVH implementation. The mesh reference tests each tetrahedron against a cube expanded and shrunk by that link segment's \(E_{\ell i}\), using separating axes:

- **Clear** if every cell is disjoint from its expanded cube.
- **Hit** if a cell intersects its shrunken cube.
- **Uncertain** if the expanded test overlaps and the shrunken test has no hit.

A coarse overlap paired with a mesh **clear** is a confirmed rejection that the coarse enclosure could not make. The deliberately selected cubes are a diagnostic set. Their counts do not estimate how often this occurs in a general planning workload. [CUDA tetrahedron–box test](_mesh_sweep_box.cu)

**Table 4. Coarse overlaps rejected by the 5 mm mesh reference**

| Robot | Probe boxes | Mesh hit | Mesh clear | Mesh uncertain | AABB overlap, mesh clear | 26-DOP overlap, mesh clear |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| ABB IRB 120 | 24 | 9 | 15 | 0 | 9 | 3 |
| Franka Panda | 24 | 10 | 14 | 0 | 8 | 2 |

Both coarse formats retained all mesh-confirmed hits. The 26-DOP test eliminated six of the AABB-only false overlaps for each robot. The mesh reference rejected three further overlaps for ABB and two for Panda. [Probe positions, verdicts and individual query times](../../../examples/SpotWeldCell/swept_volume_verdicts.json)

**Table 5. Mesh sweep construction**

| Robot | Tolerance | Refined segments | Maximum error bound | Median construction |
| --- | ---: | ---: | ---: | ---: |
| ABB IRB 120 | 10 mm | 50 | 9.71 mm | 2.501 ms |
| ABB IRB 120 | 5 mm | 90 | 4.87 mm | 4.153 ms |
| Franka Panda | 10 mm | 67 | 9.56 mm | 0.993 ms |
| Franka Panda | 5 mm | 117 | 4.90 mm | 0.983 ms |

Construction times are medians of 30 warmed runs. They include path refinement, CUDA FK and transformed vertex snapshots. Tetrahedral cells are indexed implicitly and materialized per segment when requested. [Mesh construction samples](../../../examples/SpotWeldCell/cuda_mesh_swept_volume_results.json)

~~~powershell
python -m examples.SpotWeldCell.benchmark_swept_volume_verdicts --output examples/SpotWeldCell/swept_volume_verdicts.json
python -m examples.SpotWeldCell.benchmark_cuda_mesh_swept_volume --output examples/SpotWeldCell/cuda_mesh_swept_volume_results.json
~~~

## Two moving robots

ABB IRB 120 and Franka Panda each use the five-pose joint path from the single-arm benchmark. ABB stays based at the origin. Panda is mounted at a yaw of 180 degrees. Each row uses the same Panda translation and the same two paths for all three methods.

For the mesh method, CUDA rasterizes both tetrahedral swept surfaces onto a common 25 mm world grid. A segment's error allowance expands each voxel for its tetrahedron overlap test. Disjoint occupancy certifies separation. If occupancy overlaps, the reference looks for a triangle intersection using all \(9\times 9\) pairs of original and midpoint poses. It reports an uncertain result if that test finds no witness. The mesh approximation tolerance is 5 mm.

**Table 6. Two moving swept volumes**

| Panda base offset (m) | AABB verdict | AABB generation / check (ms) | 26-DOP verdict | 26-DOP generation / check (ms) | Mesh verdict | Mesh generation / check (ms) |
| --- | --- | ---: | --- | ---: | --- | ---: |
| (0.60, 0.00, 0) | Overlap | 0.250 / 2.876 | Overlap | 0.300 / 3.628 | Hit | 105.407 / 4.003 |
| (0.85, 0.45, 0) | Overlap | 0.272 / 1.609 | Overlap | 0.302 / 2.978 | Uncertain | 204.111 / 6.881 |
| (1.15, −0.35, 0) | Overlap | 0.287 / 1.662 | Overlap | 0.378 / 2.834 | Clear | 205.719 / 0.381 |
| (1.45, 0.60, 0) | Overlap | 0.285 / 2.802 | Overlap | 0.363 / 4.390 | Clear | 204.998 / 0.391 |
| (1.80, −0.75, 0) | Overlap | 0.416 / 5.113 | Overlap | 0.479 / 6.007 | Clear | 205.286 / 0.513 |
| (3.30, 1.60, 0) | Clear | 0.254 / 0.736 | Clear | 0.298 / 0.836 | Clear | 196.950 / 0.386 |
| (1.90, 2.10, 0) | Overlap | 0.283 / 2.847 | Clear | 0.318 / 2.786 | Clear | 204.200 / 0.408 |

Timings are medians of 15 warmed runs on an RTX 5080 Laptop GPU. Generation covers both robots. The coarse check includes building both BVHs and querying them. Mesh generation includes constructing both meshes and rasterizing them. Mesh check includes shared-voxel testing and the triangle witness query when needed. Before rasterization, path refinement, FK, and vertex transformation took 5.188–9.712 ms for both robots. The selected placements exercise different outcomes. [Raw timings and BVH build breakdown](../../../examples/SpotWeldCell/moving_swept_volume_results.json)

~~~powershell
python -m examples.SpotWeldCell.benchmark_moving_swept_volumes --rounds 15 --output examples/SpotWeldCell/moving_swept_volume_results.json
~~~
