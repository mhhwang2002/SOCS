# WarpCollisionProbe 벤치마크

저장소 루트에서 CUDA 의존성을 설치한다.

```powershell
python -m pip install -e ".[collision-cuda]"
```

## 메시 배치

ABB IRB 120의 우회 클램프와 높인 클램프, Panda Two Rod 장면으로 삼각형 전체 검출을 실행한다. 출력에는 충돌 자세 수와 배치별 전체 호출 시간 및 GPU 상주 입력의 커널 실행 시간이 포함된다.

```powershell
python -m socs.collision_probe.benchmark_warp --dataset abb
python -m socs.collision_probe.benchmark_warp --dataset abb-contact
python -m socs.collision_probe.benchmark_warp --dataset panda
```

## GPU FK

같은 관절각 배치에서 CPU FK로 만든 링크 변환을 Warp에 전달하는 경로와 관절각을 직접 전달하는 Warp GPU FK 경로를 비교한다. 두 경로 모두 충돌 검사는 CUDA에서 실행한다.

```powershell
python -m socs.collision_probe.benchmark_fk --dataset abb-contact
python -m socs.collision_probe.benchmark_fk --dataset panda
```

## RRT-Connect

직렬과 배치 플래너가 같은 Warp 검사기를 사용한다. 실행기는 첫 경로 반환 시간, 관절 공간 경로 길이, 최근접 탐색 시간과 GPU 호출 수를 기록한다. 반환 이후 더 촘촘한 자세 간격으로 Warp 삼각형 재검사를 실행하고 별도로 기록한다.

```powershell
python -m socs.collision_probe.benchmark_rrt --connect both --batches 1 4 16 32
python -m socs.collision_probe.benchmark_rrt --nearest both --nearest-threads 32 64 128 256
python -m socs.collision_probe.benchmark_rrt_kernels --fk-threads 64 128 256 --collision-threads 64 128 256 512
```

ABB 1대·2대·4대 비교와 이동 상자 마감 시험은 [SpotWeldCell 실행 방법](../../../examples/SpotWeldCell/README.md)에 있다.
