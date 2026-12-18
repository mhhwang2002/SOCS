"""Shared CuPy launch code for the SOCS forward-kinematics kernel."""

from itertools import accumulate

import cupy as cp
import numpy as np


def prepare_fk(model):
    starts = list(accumulate(map(len, model.groups), initial=0))
    order = [index for group in model.groups for index in group]
    integers = tuple(cp.asarray(a, dtype=np.int32) for a in (starts, order, model.parents, model.coordinates))
    return integers + tuple(cp.asarray(a) for a in (model.axes, model.offsets, model.rotations))


def launch_fk(kernel, model, inputs, angles, threads):
    poses, groups, frames = len(angles), len(model.groups), len(model.frames)
    rotations = cp.empty((poses, frames, 3, 3), dtype=np.float64)
    origins = cp.empty((poses, frames, 3), dtype=np.float64)
    if poses and groups:
        dims = tuple(map(np.int32, (poses, groups, frames, len(model.joint_names))))
        kernel(((poses * groups + threads - 1) // threads,), (threads,),
               (cp.asarray(angles), *inputs, *dims, rotations, origins))
    return rotations, origins
