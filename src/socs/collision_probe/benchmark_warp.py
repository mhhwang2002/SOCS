"""Measure Warp CUDA triangle queries on robot meshes."""

from argparse import ArgumentParser
import json
from statistics import median
from time import perf_counter

import warp as wp

from socs.collision_probe import WarpCollisionProbe
from .benchmark_mesh import abb_input, panda_input


def measure(scene, poses, device, rounds):
    gpu = WarpCollisionProbe(scene, device=device)
    actual = gpu.check_transform_batch(poses, "triangles")
    results = []
    for size in (1, 16, 64, 256):
        samples = {"warp_end_to_end": [], "warp_device_resident": []}
        for round_index in range(rounds):
            start = round_index * len(poses) // rounds
            batch = [poses[(start + offset) % len(poses)] for offset in range(size)]
            transforms = gpu._prepare(batch, boxes=False)
            hits = gpu._buffers(len(batch))
            wp.synchronize_device(device)
            for key in samples:
                timer = perf_counter()
                if key == "warp_end_to_end":
                    gpu.check_transform_batch(batch, "triangles")
                else:
                    gpu._launch(transforms, hits, boxes=False, first_only=False)
                    wp.synchronize_device(device)
                samples[key].append((perf_counter() - timer) * 1e6)
        results.append({"batch": size, "medianBatchUs": {key: median(values) for key, values in samples.items()}})
    return {
        "scene": scene["id"], "poses": len(poses),
        "collision_poses": sum(map(bool, actual)),
        "results": results,
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", choices=("abb", "abb-contact", "panda"), required=True)
    parser.add_argument("--rounds", type=int, default=9)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    wp.config.log_level = wp.LOG_ERROR
    wp.init()
    device = wp.get_device("cuda:0")
    scene, poses = panda_input() if args.dataset == "panda" else abb_input(args.dataset == "abb-contact")
    report = measure(scene, poses, device, args.rounds)
    print(json.dumps({"warp": wp.__version__, "device": device.name, "rounds": args.rounds, **report}))


if __name__ == "__main__":
    main()
