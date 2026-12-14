"""Batched exact nearest-neighbor search over an append-only CUDA tree."""

import numpy as np
import warp as wp


@wp.kernel(enable_backward=False)
def nearest_nodes(
    nodes: wp.array[wp.float64],
    targets: wp.array2d[wp.float64],
    size: int,
    result: wp.array[int],
):
    query, lane = wp.tid()
    dimension = targets.shape[1]
    best_distance = wp.float64(1.0e300)
    best_index = size
    for node in range(lane, size, wp.block_dim()):
        distance = wp.float64(0.0)
        for axis in range(dimension):
            difference = nodes[node * dimension + axis] - targets[query, axis]
            distance += difference * difference
        if distance < best_distance:
            best_distance = distance
            best_index = node

    distance_min = wp.tile_min(wp.tile(best_distance))[0]
    if best_distance != distance_min:
        best_index = size
    index_min = wp.tile_min(wp.tile(best_index))[0]
    if lane == 0:
        result[query] = index_min


class WarpNearest:
    """Keep existing nodes on device and upload only nodes added since the last query."""

    def __init__(self, dimension, device, *, block_dim=64):
        if type(block_dim) is not int or not 1 <= block_dim <= 1024:
            raise ValueError("Nearest-neighbor block_dim must be an integer from 1 to 1024.")
        self.dimension = dimension
        self.block_dim = block_dim
        self.device = wp.get_device(device)
        if not self.device.is_cuda:
            raise ValueError("Warp nearest-neighbor search requires a CUDA device.")
        self._nodes = wp.empty(64 * dimension, dtype=wp.float64, device=self.device)
        self._uploaded = 0

    def __call__(self, nodes, targets):
        if not targets:
            return ()
        # One node has a known winner, so no CUDA transfer or reduction is needed.
        if len(nodes) == 1:
            return (0,) * len(targets)
        if len(nodes) * self.dimension > len(self._nodes):
            capacity = max(len(self._nodes) * 2, len(nodes) * self.dimension)
            expanded = wp.empty(capacity, dtype=wp.float64, device=self.device)
            if self._uploaded:
                wp.copy(expanded, self._nodes, count=self._uploaded * self.dimension)
            self._nodes = expanded
        if self._uploaded < len(nodes):
            values = np.asarray(nodes[self._uploaded:], dtype=np.float64).ravel()
            appended = wp.array(values, dtype=wp.float64, device="cpu")
            wp.copy(self._nodes, appended, dest_offset=self._uploaded * self.dimension)
            self._uploaded = len(nodes)

        requests = wp.array(np.asarray(targets, dtype=np.float64), dtype=wp.float64, device=self.device)
        result = wp.empty(len(targets), dtype=wp.int32, device=self.device)
        wp.launch_tiled(nearest_nodes, dim=len(targets), inputs=[self._nodes, requests, len(nodes)],
                        outputs=[result], block_dim=self.block_dim, device=self.device)
        return tuple(result.numpy().tolist())
