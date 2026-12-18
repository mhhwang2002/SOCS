# SOCS 충돌 검사 벤치마크

저장소 루트에서 CUDA 의존성을 설치한다.

```powershell
python -m pip install -e ".[collision-cuda]"
```

## Warp 참조 메시 배치

참조 벤치마크에는 `warp-reference`가 필요하다. ABB IRB 120의 우회 클램프와 높인 클램프, Panda Two Rod 장면으로 삼각형 전체 검출을 실행한다. 출력에는 충돌 자세 수와 배치별 전체 호출 시간 및 GPU 상주 입력의 커널 실행 시간이 포함된다.

```powershell
python -m socs.collision_probe.benchmark_warp --dataset abb
python -m socs.collision_probe.benchmark_warp --dataset abb-contact
python -m socs.collision_probe.benchmark_warp --dataset panda
```

## ABB 대상 BVH 경계 비교

높인 클램프 장면의 41개 자세에서 Warp 내장 AABB-BVH와 동일한 분할 구조를 공유하는 자체 AABB·OBB 트리를 비교한다. 자체 트리는 삼각형 중심의 중앙값으로 분할하고 OBB의 축은 각 노드의 정점 공분산으로 정한다. 소스 삼각형의 조회 AABB와 최종 교차 함수는 모든 경로에서 같다.

```powershell
python -m socs.collision_probe.benchmark_obb_bvh --rounds 7 --output examples/SpotWeldCell/obb_bvh_benchmark_results.json
```

측정 시간은 워밍업 후 자세 배치 전체의 상대 변환 준비, 전송, 충돌 검사와 결과 반환을 포함한다. BVH 구축, FK 및 방문 수 계측은 별도로 수행한다. 노드 방문 수에는 경계 검사에서 탈락한 노드도 포함한다. Warp 1.20.1의 내장 트리 방문 수는 별도 계측으로 얻고, 모든 작업의 삼각형 검사 횟수를 공개 조회 함수의 결과와 대조한다.

## 직접 CUDA와 Warp 비교

같은 ABB 높인 클램프 장면에서 CuPy `RawKernel`로 SOCS CUDA C++ 커널을 실행한다. 직접 CUDA 경로에서는 AABB, OBB, 구, 26-DOP가 같은 트리 분할과 삼각형 리프를 공유한다. 26-DOP 검사는 조회 AABB를 13방향으로 투영하고, 어느 방향에서든 투영 구간이 분리되면 해당 노드를 건너뛴다.

```powershell
python -m pip install -e ".[collision-cuda,warp-reference]"
python -m socs.collision_probe.benchmark_raw_cuda --rounds 15 --output examples/SpotWeldCell/raw_cuda_bvh_results.json
```

`--backend direct`는 Warp 없이 실행한다. 비교 실행은 Warp 내장 AABB와 동일 분할의 Warp AABB·OBB도 측정하며, 자세별 충돌 쌍의 일치를 확인한다. 최종 삼각형 교차는 직접 CUDA의 경우 SOCS 분리축 함수, Warp의 경우 Warp 함수를 사용한다.

강체 링크는 로컬 BVH를 배치마다 재사용한다. 갱신 시간은 사전 계산된 링크 변환에서 상대 변환을 만들고 GPU에 전송하는 시간이다. 검사 시간은 결과 버퍼 준비, GPU 검사와 결과 회수를 포함한다. 총 시간은 반복별 갱신과 검사 시간을 합한 뒤 중앙값을 구한다. 초기 트리 구축과 FK는 측정에서 제외한다. 커널 시간과 노드 방문 수는 별도로 계측한다.

## Stanford 메시 장애물

ABB 높인 클램프 예제의 41개 자세와 Panda Two Rod 예제의 12개 자세를 사용한다. 각 장면에 Bunny와 Dragon을 함께 배치하고, 장애물 높이는 첫 자세에서 계산한 한 팔의 메시 높이의 80%로 맞춘다. 장애물 바닥 중심의 `(x, z)`는 ABB에서 `(0.70, 0.00) m`, Panda에서 `(0.00, 0.10) m`다. `y`는 Bunny가 −0.26 m, Dragon이 +0.26 m다. 두 장면 모두 팔–장애물 쌍을 검사하며 Panda에서는 서로 다른 두 팔 사이의 쌍도 검사한다. 기존 고정물과 각 팔 내부의 쌍은 측정에서 제외한다.

직접 CUDA로 네 BVH 경계를 실행해 총 8개 조건에서 자세별 전체 충돌 쌍을 대조한다. 초기 BVH 구축 이후 15회 반복한 검사 시간의 중앙값을 기록한다.

```powershell
python -m socs.collision_probe.benchmark_stanford_obstacles --rounds 15 --output examples/SpotWeldCell/stanford_obstacle_all_pairs.json
```

[장애물 메시와 출처](data/stanford_obstacles/README.md)

## GPU FK

같은 관절각 배치에서 CPU FK로 만든 링크 변환을 CUDA 검사기에 전달하는 경로와 관절각을 직접 전달하는 SOCS GPU FK 경로를 비교한다. 두 경로 모두 충돌 검사는 CUDA에서 실행한다.

```powershell
python -m socs.collision_probe.benchmark_fk --dataset abb-contact
python -m socs.collision_probe.benchmark_fk --dataset panda
```

## RRT-Connect

RRT 성능 비교의 기준 플래너는 `BatchedRRTConnect`다. 기준 충돌 검사기는 AABB를 사용하는 `CudaCollisionProbe`다.

`SerialRRTConnect`와 `BatchedRRTConnect`는 같은 `CudaCollisionProbe`를 사용하고, 두 플래너 모두 `solve(start, goal)`로 실행한다. 실행기는 첫 경로 반환 시간, 관절 공간 경로 길이, 최근접 탐색 시간과 GPU 호출 수를 기록한다. 반환 이후 더 촘촘한 자세 간격으로 CUDA 삼각형 재검사를 실행하고 별도로 기록한다. [플래너 인터페이스](../planning/RRTConnectAlgorithm.md#python-interface)

```powershell
python -m socs.collision_probe.benchmark_rrt --connect both --batches 1 4 16 32
python -m socs.collision_probe.benchmark_rrt --nearest both --nearest-threads 32 64 128 256
```

`--bvh-bounds`는 `aabb`(기본), `obb`, `sphere`, `26-dop`를 받는다. GPU 최근접 탐색과 기존 Warp 커널 프로파일에는 `warp-reference`가 필요하다.

ABB 1대·2대·4대 비교와 이동 상자 마감 시험은 [SpotWeldCell 실행 방법](../../../examples/SpotWeldCell/README.md)에 있다.
