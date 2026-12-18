"""Measure CPU FK and SOCS CUDA FK feeding the same CUDA collision probe."""

from argparse import ArgumentParser
import json
from statistics import median
from time import perf_counter

import numpy as np
import cupy as cp

from . import create_collision_probe
from .benchmark_mesh import abb_input, panda_input


def measure(dataset, rounds):
    if dataset == "panda":
        scene, reference, model, angles = panda_input(with_kinematics=True)
    else:
        scene, reference, model, angles = abb_input(dataset == "abb-contact", with_kinematics=True)
    angles = model.joint_batch(angles)
    link_ids = tuple(reference[0])
    probe = create_collision_probe(scene, kinematics=model)

    def cpu_pipeline(batch):
        return probe.check_transform_batch(model.transforms(batch, link_ids))

    def cuda_pipeline(batch):
        return probe.check_batch(batch)

    expected = probe.check_transform_batch(reference)
    if cpu_pipeline(angles) != expected or cuda_pipeline(angles) != expected:
        raise RuntimeError(f"FK pipelines disagree with the reference poses for {scene['id']}")

    results = []
    pipelines = {"cpu_fk": cpu_pipeline, "cuda_fk": cuda_pipeline}
    for size in (1, 256, 1024, 4096):
        samples = {name: [] for name in pipelines}
        warmup = angles[np.arange(size) % len(angles)]
        for pipeline in pipelines.values():
            pipeline(warmup)
        for round_index in range(rounds):
            indices = (round_index * len(angles) // rounds + np.arange(size)) % len(angles)
            batch = angles[indices]
            names = list(pipelines) if round_index % 2 == 0 else list(reversed(pipelines))
            for name in names:
                start = perf_counter()
                pairs = pipelines[name](batch)
                samples[name].append((perf_counter() - start) * 1000)
                if pairs != [expected[index] for index in indices]:
                    raise RuntimeError(f"{name} disagrees with the reference for {scene['id']}, batch {size}")
        results.append({
            "batch": size,
            "medianBatchMs": {name: median(values) for name, values in samples.items()},
            "samplesBatchMs": samples,
        })
    return {
        "scene": scene["id"], "referencePoses": len(angles), "jointCount": angles.shape[1],
        "device": probe.device.name, "cupy": cp.__version__,
        "rounds": rounds, "results": results,
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", choices=("abb", "abb-contact", "panda"), required=True)
    parser.add_argument("--rounds", type=int, default=7)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    print(json.dumps(measure(args.dataset, args.rounds)))


if __name__ == "__main__":
    main()
