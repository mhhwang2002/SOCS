# SOCS
Simulation and Optimization of Complex Systems

A research platform for:
- System modeling
- Discrete-event simulation
- Graph algorithms
- Optimization engines
- Hierarchical decision-making

## RMFS CUDA sweep checks

RMFS uses CPU geometry by default. Set `SOCS_RMFS_CUDA_LIBRARY` to load the
optional CUDA backend for movement admission and extension endpoint clearance.
It checks batches of axis-aligned swept boxes in double precision. The DEVS
event loop, FIFO decisions, and release processing run on the CPU. A configured
library or GPU failure stops the run with an error.

On Windows, run the following in a PowerShell with the Visual Studio x64 C++
build environment and CUDA Toolkit on PATH. Replace `sm_86` with the target
GPU architecture as needed. Run from the repository root with SOCS installed
in the active Python environment.

```powershell
New-Item -ItemType Directory -Force tmp | Out-Null
nvcc -shared -arch=sm_86 -o tmp/rmfs_sweep_cuda.dll examples/RMFS/sweep_cuda.cu
$env:SOCS_RMFS_CUDA_LIBRARY = (Resolve-Path tmp/rmfs_sweep_cuda.dll).Path
python -m examples.RMFS.DEVSModelCreator --robots 10 --orders 10 --rolling-passage allow --crossing-stops allow
python -m pytest tests/examples/RMFS/test_sweep_cuda.py
```

Remove the environment variable with
`Remove-Item Env:SOCS_RMFS_CUDA_LIBRARY` to return to CPU execution. Small
collision batches can take longer on CUDA due to data transfers and kernel
launches.

## CUDA batch simulation

`socs.devs.batch.simulate_batch` runs independent replications of one
autonomous, deterministic, finite-state DEVS model. Each CUDA thread runs one
replication in event order. The table indices identify states, and each
entry gives the state's time advance or the destination of its internal
transition. Use `float("inf")` for a passive state.

Install with `python -m pip install -e ".[cuda]"` for CUDA 13 on a system with
a compatible NVIDIA driver. See the [CuPy installation guide](https://docs.cupy.dev/en/stable/install.html).
If CuPy cannot find the CUDA headers or NVRTC on Windows with a wheel-based
installation, set `CUDA_PATH` to the `nvidia/cu13` directory under the active
environment's `site-packages` and add its `bin/x86_64` directory to `PATH`.

```python
from socs.devs.batch import simulate_batch

results = simulate_batch(
    time_advances=[1.0, 2.0, float("inf")],
    next_states=[1, 2, 2],
    initial_states=[0, 1, 2] * 4096,
    end_time=10.0,
    backend="cuda",
)
```

Use `backend="cpu"` (the default) to run the same tables without CUDA. Each
result contains the final state, event count, next scheduled event time, and
whether the event limit stopped the run early. The time boundary is exclusive,
as in `TESEnginBase`. This API handles internal transitions and summary
results. Use `TESEnginBase` for external inputs, coupled models, and event output.
