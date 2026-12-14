# WarpCollisionProbe CUDA 호출 흐름

`create_collision_probe()`는 `WarpCollisionProbe`를 생성한다. 기구학 모델을 연결하면 기본 호출에서 GPU FK를 수행한다. 저장소 루트에서 `python -m pip install -e ".[collision-cuda]"`로 설치한다.

```python
from socs.collision_probe import create_collision_probe

probe = create_collision_probe(scene, kinematics=model)
pairs = probe.check(
    joint_angles,
    accuracy_mode="triangles",
    stop_mode="first_detection",
)
batch_pairs = probe.check_batch(
    joint_angle_batch,
    accuracy_mode="leaf_bounding_volumes",
    stop_mode="all_detection",
)
```

기본 GPU는 `cuda:0`이며 `device`로 다른 CUDA 장치를 선택할 수 있다. CUDA 장치가 필요하다. `check_batch()`는 입력 자세 순서대로 결과를 반환한다. 이미 계산된 링크 변환으로 검사하려면 `check_transform_batch()`를 호출한다. 기구학 모델이 없는 CUDA 검사기의 `check()` 및 `check_batch()`도 링크 변환 입력을 받는다. 각 자세의 변환은 모든 링크 ID를 `origin`과 `basis`에 매핑한다. `origin`은 링크 프레임의 월드 원점이고 `basis`의 각 행은 링크의 로컬 좌표축을 월드 좌표계로 나타낸 방향 벡터다.

## 관절각 배치 입력과 GPU FK

[KinematicModel](kinematics.py)은 부모가 자식보다 먼저 나오는 고정·회전 프레임을 받는다. 고정 프레임은 입력 관절각을 소비하지 않는다. 기구학 모델을 연결한 `check()`는 `(D,)`, `check_batch()`는 `(N, D)` 형태의 관절각을 받는다. 열 순서는 `model.joint_names`, 값은 라디안이다. ABB IRB 120은 `D=6`, Panda Two Rod는 두 팔의 7축을 이어 `D=14`다. Panda 그리퍼 좌표는 고정했다.

Warp의 FK 커널은 `자세 × 독립 로봇 트리`를 병렬로 계산한다. 각 로봇 트리 안에서 부모 프레임을 먼저 계산한다. 후속 CUDA 커널은 GPU상에서 링크 쌍의 상대 변환을 만들고 이를 충돌 커널에 전달한다. GPU에서 계산한 링크 변환은 계속 GPU에 두고, 충돌 쌍만 호스트로 반환한다.

## BatchedRRTConnect에서 사용

```python
from socs.collision_probe import create_collision_probe
from socs.planning import BatchedRRTConnect

probe = create_collision_probe(scene, kinematics=model)
planner = BatchedRRTConnect(probe, limits=joint_limits, batch_size=32, edge_resolution=0.025)
path = planner.solve(start_angles, goal_angles, seed=7)
```

한 라운드의 후보 엣지는 트리의 동일한 상태에서 계산한다. 후보별로 양 끝점과 중간 관절 자세를 생성해 하나의 자세 스트림으로 모으고, 최대 `pose_batch_size`개씩 GPU FK와 충돌 검사에 전달한다. `edge_resolution`은 인접 샘플에서 단일 관절각이 변하는 최대 간격이며 단위는 라디안이다. `Connect`는 진행 중인 후보마다 한 스텝을 제안하고 그 엣지들을 한 번에 검사한다. 충돌한 후보를 제외하고 유효한 스텝을 반대편 트리에 추가한 뒤 다음 라운드로 넘어간다. `batch_connect=False`는 직렬 `Connect` 비교용 옵션이다. 이산 샘플 사이의 교차와 장애물의 시간별 움직임은 검사 범위 밖이다.

`nearest_backend="gpu"`를 지정하면 Extend와 Connect가 각 라운드의 목표별 최근접 노드를 Warp에서 함께 찾는다. 기본 최근접 탐색은 CPU이며, GPU 방식에서도 트리 삽입은 CPU에서 수행한다. [최근접 탐색 측정 명령](BENCHMARKS.md#rrt-connect)

`nearest_block_dim`은 GPU 최근접 검색의 블록당 스레드 수를 정한다(기본 64). `create_collision_probe()`의 `fk_block_dim`과 `collision_block_dim`은 각각 FK·상대 변환 커널과 충돌 커널에 적용한다(기본값 각각 256). `batch_size`는 후보 수를 정하는 별도 설정이다. [블록 크기 측정 명령](BENCHMARKS.md#rrt-connect)

## GPU 작업 단위

| 정확도 모드 | 병렬 작업 | 판정 |
| --- | --- | --- |
| `leaf_bounding_volumes` | 자세 × 후보 쌍 | 상대 좌표계에서 두 OBB의 분리축을 검사한다. |
| `triangles` | 자세 × 후보 쌍의 소스 삼각형 | 삼각형 수가 적은 쪽을 소스로 삼는다. 상대 변환을 적용한 소스 삼각형의 AABB로 대상 메시 BVH를 조회하고, 후보 면과의 교차를 검사한다. |

두 정확도 모드는 같은 후보 쌍 목록을 사용한다. 장애물끼리와 직접 연결된 부모–자식 링크 쌍은 제외한다. 박스 데이터는 장면 생성 시 GPU에 올리고, 메시 BVH는 첫 삼각형 쿼리에서 구축해 재사용한다.

`all_detection`은 자세별 충돌 쌍을 전부 모은다. `first_detection`은 자세별로 사전순 첫 쌍을 반환한다. GPU 작업은 발견된 쌍의 인덱스를 원자적으로 낮추고, 시작할 때 이미 더 앞선 충돌 쌍이 있으면 자신의 검사를 건너뛴다. 이미 실행 중인 작업은 병렬로 완료될 수 있다.

배치 크기는 자세 수다. 각 자세에는 전체 링크 변환이 들어간다. 래퍼는 배치 크기에 고정 상한을 두지 않는다. 실제 상한은 장면별 작업 수, 호스트·GPU 메모리, CUDA 실행 환경에 따라 달라진다.
