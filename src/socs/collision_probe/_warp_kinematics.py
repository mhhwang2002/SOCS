"""CUDA kernels that keep FK outputs on device for collision queries."""

from itertools import accumulate

import numpy as np
import warp as wp


@wp.kernel(enable_backward=False)
def forward_kinematics(
    angles: wp.array2d[wp.float64],
    group_starts: wp.array[int],
    frame_order: wp.array[int],
    parents: wp.array[int],
    coordinates: wp.array[int],
    axes: wp.array[wp.vec3d],
    offsets: wp.array[wp.vec3d],
    fixed_rotations: wp.array[wp.mat33d],
    rotations: wp.array2d[wp.mat33d],
    origins: wp.array2d[wp.vec3d],
):
    pose, group = wp.tid()
    for step in range(group_starts[group], group_starts[group + 1]):
        index = frame_order[step]
        coordinate = coordinates[index]
        rotation = fixed_rotations[index]
        if coordinate >= 0:
            axis = axes[index]
            zero = wp.float64(0.0)
            skew = wp.mat33d(zero, -axis[2], axis[1], axis[2], zero, -axis[0], -axis[1], axis[0], zero)
            angle = angles[pose, coordinate]
            motion = wp.identity(n=3, dtype=wp.float64) + wp.sin(angle) * skew + (wp.float64(1.0) - wp.cos(angle)) * (skew @ skew)
            rotation = rotation @ motion
        origin = offsets[index]
        parent = parents[index]
        if parent >= 0:
            origin = origins[pose, parent] + rotations[pose, parent] @ origin
            rotation = rotations[pose, parent] @ rotation
        rotations[pose, index] = rotation
        origins[pose, index] = origin


@wp.func
def relative_frame(
    pose: int, items: wp.vec2i, mapping: wp.array[int],
    rotations: wp.array2d[wp.mat33d], origins: wp.array2d[wp.vec3d],
    static_rotations: wp.array[wp.mat33d], static_origins: wp.array[wp.vec3d],
):
    source, target = items[0], items[1]
    source_frame, target_frame = mapping[source], mapping[target]
    source_rotation = wp.mat33d(static_rotations[source])
    target_rotation = wp.mat33d(static_rotations[target])
    source_origin = wp.vec3d(static_origins[source])
    target_origin = wp.vec3d(static_origins[target])
    if source_frame >= 0:
        source_rotation = wp.mat33d(rotations[pose, source_frame])
        source_origin = wp.vec3d(origins[pose, source_frame])
    if target_frame >= 0:
        target_rotation = wp.mat33d(rotations[pose, target_frame])
        target_origin = wp.vec3d(origins[pose, target_frame])
    inverse = wp.transpose(target_rotation)
    return inverse @ source_rotation, inverse @ (source_origin - target_origin)


@wp.kernel(enable_backward=False)
def relative_boxes(
    pairs: wp.array[wp.vec2i], mapping: wp.array[int],
    rotations: wp.array2d[wp.mat33d], origins: wp.array2d[wp.vec3d],
    static_rotations: wp.array[wp.mat33d], static_origins: wp.array[wp.vec3d],
    output_rotations: wp.array2d[wp.mat33d], output_origins: wp.array2d[wp.vec3d],
):
    pose, pair = wp.tid()
    rotation, origin = relative_frame(pose, pairs[pair], mapping, rotations, origins, static_rotations, static_origins)
    output_rotations[pose, pair] = rotation
    output_origins[pose, pair] = origin


@wp.kernel(enable_backward=False)
def relative_meshes(
    pairs: wp.array[wp.vec2i], mapping: wp.array[int],
    rotations: wp.array2d[wp.mat33d], origins: wp.array2d[wp.vec3d],
    static_rotations: wp.array[wp.mat33d], static_origins: wp.array[wp.vec3d],
    output_rotations: wp.array2d[wp.mat33], output_origins: wp.array2d[wp.vec3],
):
    pose, pair = wp.tid()
    rotation, origin = relative_frame(pose, pairs[pair], mapping, rotations, origins, static_rotations, static_origins)
    output_rotations[pose, pair] = wp.mat33(rotation)
    output_origins[pose, pair] = wp.vec3(origin)


class WarpKinematics:
    def __init__(self, model, item_ids, link_ids, static_rotations, static_origins, device, *, block_dim=256):
        self.model = model
        self.device = device
        self.block_dim = block_dim
        missing = link_ids - model.indices.keys()
        if missing:
            raise ValueError(f"Missing kinematic frames for links: {sorted(missing)}")
        self.mapping = wp.array(
            np.asarray([model.indices[name] if name in link_ids else -1 for name in item_ids], dtype=np.int32),
            dtype=wp.int32, device=device)
        self.static_rotations = wp.array(static_rotations, dtype=wp.mat33d, device=device)
        self.static_origins = wp.array(static_origins, dtype=wp.vec3d, device=device)
        self.inputs = (
            wp.array(list(accumulate(map(len, model.groups), initial=0)), dtype=wp.int32, device=device),
            wp.array(list(index for group in model.groups for index in group), dtype=wp.int32, device=device),
            wp.array(model.parents, dtype=wp.int32, device=device),
            wp.array(model.coordinates, dtype=wp.int32, device=device),
            wp.array(model.axes, dtype=wp.vec3d, device=device),
            wp.array(model.offsets, dtype=wp.vec3d, device=device),
            wp.array(model.rotations, dtype=wp.mat33d, device=device),
        )

    def world_frames(self, angles):
        shape = (len(angles), len(self.model.frames))
        rotations = wp.empty(shape, dtype=wp.mat33d, device=self.device)
        origins = wp.empty(shape, dtype=wp.vec3d, device=self.device)
        if len(angles) and self.model.groups:
            device_angles = wp.array(angles, dtype=wp.float64, device=self.device)
            wp.launch(forward_kinematics, (len(angles), len(self.model.groups)),
                      inputs=[device_angles, *self.inputs], outputs=[rotations, origins],
                      block_dim=self.block_dim, device=self.device)
        return rotations, origins

    def relative_transforms(self, angles, pairs, *, boxes):
        rotations, origins = self.world_frames(angles)
        shape = (len(angles), len(pairs))
        result_rotation = wp.empty(shape, dtype=wp.mat33d if boxes else wp.mat33, device=self.device)
        result_origin = wp.empty(shape, dtype=wp.vec3d if boxes else wp.vec3, device=self.device)
        wp.launch(relative_boxes if boxes else relative_meshes, shape,
                  inputs=[pairs, self.mapping, rotations, origins, self.static_rotations, self.static_origins],
                  outputs=[result_rotation, result_origin], block_dim=self.block_dim, device=self.device)
        return result_rotation, result_origin
