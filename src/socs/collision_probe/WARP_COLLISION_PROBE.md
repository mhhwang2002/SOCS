# WarpCollisionProbe CUDA 호출 흐름

이 문서는 성능 비교용 Warp 참조 구현을 설명한다. 현재 기본 검사기의 흐름과 네 가지 BVH 경계 옵션은 [CudaCollisionProbe 알고리듬](CUDA_COLLISION_PROBE.md)에 정리한다.

`WarpCollisionProbe`를 직접 생성해 참조 경로를 실행한다. 기구학 모델을 연결하면 GPU FK를 수행한다. 저장소 루트에서 `python -m pip install -e ".[warp-reference]"`로 설치한다.

```python
from socs.collision_probe.warp_probe import WarpCollisionProbe

probe = WarpCollisionProbe(scene, kinematics=model)
pairs = probe.check(
    joint_angles,
)
batch_pairs = probe.check_batch(
    joint_angle_batch,
)
```

기본 GPU는 `cuda:0`이며 `device`로 다른 CUDA 장치를 선택할 수 있다. CUDA 장치가 필요하다. `check_batch()`는 입력 자세 순서대로 결과를 반환한다. 이미 계산된 링크 변환으로 검사하려면 `check_transform_batch()`를 호출한다. 기구학 모델이 없는 CUDA 검사기의 `check()` 및 `check_batch()`도 링크 변환 입력을 받는다. 각 자세의 변환은 모든 링크 ID를 `origin`과 `basis`에 매핑한다. `origin`은 링크 프레임의 월드 원점이고 `basis`의 각 행은 링크의 로컬 좌표축을 월드 좌표계로 나타낸 방향 벡터다.

## 관절각 배치 입력과 GPU FK

[KinematicModel](kinematics.py)은 부모가 자식보다 먼저 나오는 고정·회전 프레임을 받는다. 고정 프레임은 입력 관절각을 소비하지 않는다. 기구학 모델을 연결한 `check()`는 `(D,)`, `check_batch()`는 `(N, D)` 형태의 관절각을 받는다. 열 순서는 `model.joint_names`, 값은 라디안이다. ABB IRB 120은 `D=6`, Panda Two Rod는 두 팔의 7축을 이어 `D=14`다. Panda 그리퍼 좌표는 고정했다.

Warp의 FK 커널은 `자세 × 독립 로봇 트리`를 병렬로 계산한다. 각 로봇 트리 안에서 부모 프레임을 먼저 계산한다. 후속 CUDA 커널은 GPU상에서 링크 쌍의 상대 변환을 만들고 이를 충돌 커널에 전달한다. GPU에서 계산한 링크 변환은 계속 GPU에 두고, 충돌 쌍만 호스트로 반환한다.

## BatchedRRTConnect에서 사용

```python
from socs.collision_probe.warp_probe import WarpCollisionProbe
from socs.planning import BatchedRRTConnect

probe = WarpCollisionProbe(scene, kinematics=model)
planner = BatchedRRTConnect(probe, limits=joint_limits, batch_size=32, edge_resolution=0.025)
path = planner.solve(start_angles, goal_angles, seed=7)
```

한 라운드의 후보 엣지는 트리의 동일한 상태에서 계산한다. 후보별로 양 끝점과 중간 관절 자세를 생성해 하나의 자세 스트림으로 모으고, 최대 `pose_batch_size`개씩 GPU FK와 충돌 검사에 전달한다. `edge_resolution`은 인접 샘플에서 단일 관절각이 변하는 최대 간격이며 단위는 라디안이다. `Connect`는 진행 중인 후보마다 한 스텝을 제안하고 그 엣지들을 한 번에 검사한다. 충돌한 후보를 제외하고 유효한 스텝을 반대편 트리에 추가한 뒤 다음 라운드로 넘어간다. `batch_connect=False`는 직렬 `Connect` 비교용 옵션이다. 이산 샘플 사이의 교차와 장애물의 시간별 움직임은 검사 범위 밖이다.

`nearest_backend="gpu"`를 지정하면 Extend와 Connect가 각 라운드의 목표별 최근접 노드를 Warp에서 함께 찾는다. 기본 최근접 탐색은 CPU이며, GPU 방식에서도 트리 삽입은 CPU에서 수행한다. [최근접 탐색 측정 명령](BENCHMARKS.md#rrt-connect)

`nearest_block_dim`은 GPU 최근접 검색의 블록당 스레드 수를 정한다(기본 64). `WarpCollisionProbe`의 `fk_block_dim`과 `collision_block_dim`은 각각 FK·상대 변환 커널과 충돌 커널에 적용한다(기본값 각각 256). `batch_size`는 후보 수를 정하는 별도 설정이다. [블록 크기 측정 명령](BENCHMARKS.md#rrt-connect)

## GPU 작업 단위

GPU 작업 하나는 한 자세에서 후보 형상 쌍의 소스 삼각형 하나를 처리한다. 변환된 소스 삼각형의 AABB로 대상 메시 BVH를 조회하고, 실제 삼각형–삼각형 교차로 충돌을 판정한다. 장애물끼리와 직접 연결된 부모–자식 링크 쌍은 제외한다. 메시 BVH는 첫 삼각형 쿼리에서 구축해 재사용한다. [Mesh BVH collision algorithm](#mesh-bvh-collision-algorithm)

자세마다 검출된 충돌 쌍을 모두 반환한다.

배치 크기는 자세 수다. 각 자세에는 전체 링크 변환이 들어간다. 래퍼는 배치 크기에 고정 상한을 두지 않는다. 실제 상한은 장면별 작업 수, 호스트·GPU 메모리, CUDA 실행 환경에 따라 달라진다.

## Mesh BVH collision algorithm

The caller creates the probe once and can then submit many batches. Initialization prepares the candidate pairs and chooses the source and target for each pair. The triangle check uses that scene state and calls mesh preparation on demand. The first nonempty triangle check with candidate pairs builds the local BVHs and GPU tasks. Later checks reuse them and update the relative transforms.

| Input | Meaning |
| --- | --- |
| `scene` | Robot links and their parent relationships, obstacle geometry and poses, and any explicitly excluded collision pairs. Collision queries use the link and obstacle meshes. |
| `pose_batches` | A sequence of batches. Each batch contains either joint configurations for the configured kinematic model or precomputed world transforms for all robot links at each pose. |

Notation uses plain Unicode. `L` and `O` are the link and obstacle sets, `E` contains direct parent–child pairs and explicit exclusions, and `Mᵢ` is the triangle set of item `i`. `P[k]` is pair `k` in sorted order. `(sₖ,tₖ)` orders its source and target by triangle count, preserving the pair order on ties. `(Rᵢ,pᵢ)` is the world rotation and origin of item `i` at pose `q`. `t_s` is the source triangle, `t_t` is the target triangle, and `t_s′` is the source triangle expressed in the target frame. `ε = 10⁻⁷` pads the query AABB.

```text
 1  RUN_TRIANGLE_CHECKS(scene, pose_batches)
 2      S ← CREATE_SORTED_MESH_PAIRS(scene)
 3      for Q ∈ pose_batches:
 4          yield CHECK_TRIANGLES(S, Q)

 5  CREATE_SORTED_MESH_PAIRS(scene)
 6      P ← SORT(({ {i,j} : i,j ∈ L, i ≠ j } ∪ { {i,j} : i ∈ L, j ∈ O }) ∖ E)   # sort by IDs
 7      (sₖ,tₖ) ← SORT_BY_TRIANGLE_COUNT(P[k])       ∀ k     # sort by number of triangles
 8      return S ← (P, (sₖ,tₖ)ₖ, cache = ∅)

 9  CHECK_TRIANGLES(S, Q)
10      if |Q| = 0 ∨ |P| = 0: return [∅ for q ∈ Q]
11      if cache = ∅: CREATE_MESH_BVHs(S)
12      F(q) ← FK(q) or supplied transforms ∀ q ∈ Q  # FK in CUDA for joint-angle input
13      R(q,k) ← Rₜᵀ Rₛ  ∀ (q,k) # source-to-target rotation, CUDA or CPU
14      d(q,k) ← Rₜᵀ (pₛ − pₜ)  ∀ (q,k) # source origin in target coordinates, CUDA or CPU
15      H(q,k) ← 0 ∀ (q,k)  # CUDA: H flags each colliding pair
16      parallel for (q,(k,t_s)) ∈ Q × tasks:  # in CUDA
17          t_s′ ← { R(q,k)v + d(q,k) : v ∈ t_s } # transform source triangle into target coordinates
18          B ← ∏ⱼ [min(vⱼ : v ∈ t_s′) − ε, max(vⱼ : v ∈ t_s′) + ε]
19          for t_t ∈ BVH_QUERY(BVHₜ, B):                              # NVIDIA Warp: BVH_QUERY
20              if TRI_INTERSECT(t_s′,t_t):                            # NVIDIA Warp
21                  ATOMIC_SET(H(q,k),1)
22                  break
23      return [{ P[k] : H(q,k) = 1 } for q ∈ Q]

24  CREATE_MESH_BVHs(S)
25      BVHᵢ ← BUILD_BVH(Mᵢ)                 ∀ i ∈ L ∪ O             # NVIDIA Warp
26      tasks ← { (k,t_s) : t_s ∈ Mₛ, s = sₖ }  # (mesh-pair index, source triangle)
27      cache ← (BVH, tasks)
```

`RUN_TRIANGLE_CHECKS` describes the caller's workflow. `CREATE_SORTED_MESH_PAIRS` corresponds to probe construction. `CHECK_TRIANGLES` represents a triangle-mode query, which calls `_prepare_meshes()` in Python. The implementation checks the cache inside `_prepare_meshes()`.

The SOCS-authored CUDA kernel transforms the three source vertices and computes their per-axis minimum and maximum in the target frame. It calls NVIDIA Warp's `wp.mesh_query_aabb()` and `wp.mesh_query_next()` to traverse the BVH, then `warp.geometry.intersect_tri_tri()` to test each returned triangle. SOCS records the collision pair when the test succeeds. [Collision kernel](warp_probe.py#L20)

An ABB IRB 120 with its base, six arm links, and one box obstacle has eight mesh BVHs. With direct parent–child exclusions and no additional exclusions, there are 15 internal robot pairs and seven link–obstacle pairs. Using the repository's ABB meshes and a 12-triangle box yields 51,982 source triangle tasks per pose. Each task performs one BVH query and can test zero or more candidate triangles. [Pair generation](_scene.py) · [Warp implementation](warp_probe.py)

RRT-Connect samples configurations along each candidate edge and submits those poses to the probe. An edge fails validation when any sampled pose reports a collision. [RRT-Connect edge validation](../planning/RRTConnectAlgorithm.md#algorithm-4-cuda-edge-validation)
