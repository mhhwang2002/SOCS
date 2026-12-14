"""Ordered rigid frames for batched revolute-joint forward kinematics."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class KinematicFrame:
    name: str
    parent: str | None
    offset: tuple = (0.0, 0.0, 0.0)
    rotation: tuple = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    axis: tuple | None = None


class KinematicModel:
    """Parent-before-child frames, with one input angle per non-fixed frame."""

    def __init__(self, frames):
        self.frames = tuple(frames)
        self.indices = {}
        parents, coordinates, roots, joint_names, axes = [], [], [], [], []
        groups = []
        for index, frame in enumerate(self.frames):
            if frame.name in self.indices:
                raise ValueError(f"Duplicate kinematic frame {frame.name!r}.")
            if frame.parent is not None and frame.parent not in self.indices:
                raise ValueError(f"Parent of {frame.name!r} must precede it.")
            parent = self.indices[frame.parent] if frame.parent is not None else -1
            if parent == -1:
                groups.append([])
            group = len(groups) - 1 if parent == -1 else roots[parent]
            groups[group].append(index)
            roots.append(group)
            parents.append(parent)
            axis = np.asarray(frame.axis if frame.axis is not None else (0, 0, 0), dtype=float)
            if axis.shape != (3,) or (frame.axis is not None and not np.isclose(np.linalg.norm(axis), 1.0)):
                raise ValueError(f"Revolute axis for {frame.name!r} must be a unit vector.")
            axes.append(axis)
            coordinates.append(-1 if frame.axis is None else len(joint_names))
            if frame.axis is not None:
                joint_names.append(frame.name)
            self.indices[frame.name] = index
        self.joint_names = tuple(joint_names)
        self.parents = np.asarray(parents, dtype=np.int32)
        self.coordinates = np.asarray(coordinates, dtype=np.int32)
        self.groups = tuple(tuple(group) for group in groups)
        self.axes = np.asarray(axes, dtype=float).reshape(-1, 3)
        self.offsets = np.asarray([frame.offset for frame in self.frames], dtype=float).reshape(-1, 3)
        self.rotations = np.asarray([frame.rotation for frame in self.frames], dtype=float).reshape(-1, 3, 3)

    def joint_batch(self, joint_angles):
        batch = np.asarray(joint_angles, dtype=np.float64)
        expected = len(self.joint_names)
        if batch.ndim != 2 or batch.shape[1] != expected or not np.isfinite(batch).all():
            raise ValueError(f"Expected a finite joint angle array shaped (pose_count, {expected}).")
        return batch

    def world_frames(self, joint_angles):
        """Return CPU rotation matrices and origins shaped by pose and frame."""
        angles = self.joint_batch(joint_angles)
        rotations = np.empty((len(angles), len(self.frames), 3, 3))
        origins = np.empty((len(angles), len(self.frames), 3))
        for index, (parent, coordinate) in enumerate(zip(self.parents, self.coordinates, strict=True)):
            rotation = self.rotations[index]
            if coordinate >= 0:
                x, y, z = self.axes[index]
                skew = np.array(((0, -z, y), (z, 0, -x), (-y, x, 0)))
                angle = angles[:, coordinate, None, None]
                motion = np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * (skew @ skew)
                rotation = rotation @ motion
            offset = self.offsets[index]
            if parent < 0:
                rotations[:, index] = rotation
                origins[:, index] = offset
            else:
                rotations[:, index] = rotations[:, parent] @ rotation
                origins[:, index] = origins[:, parent] + rotations[:, parent] @ offset
        return rotations, origins

    def transforms(self, joint_angles, link_ids):
        """Convert a CPU FK batch to the collision probe's per-link mappings."""
        identifiers = [(name, self.indices[name]) for name in link_ids]
        rotations, origins = self.world_frames(joint_angles)
        return [{name: {"origin": origins[row, index], "basis": rotations[row, index].T}
                 for name, index in identifiers}
                for row in range(len(rotations))]
