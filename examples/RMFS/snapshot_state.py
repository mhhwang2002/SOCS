"""Copy RMFS state containers while sharing immutable path geometry."""

from collections import deque
from copy import deepcopy

from socs.spatial import AABB, Path, PathPosition, Subpath
from .planar_geometry import TuplePath


_IMMUTABLE_TYPES = {type(None), bool, int, float, str, bytes,
                    AABB, Path, PathPosition, Subpath, TuplePath}


def copy_state(value):
    kind = type(value)
    if kind in _IMMUTABLE_TYPES:
        return value
    if kind is dict:
        return {key: copy_state(item) for key, item in value.items()}
    if kind is list:
        return [copy_state(item) for item in value]
    if kind is tuple:
        items = tuple(map(copy_state, value))
        return value if all(a is b for a, b in zip(items, value)) else items
    if kind is set:
        return value.copy()
    if kind is deque:
        return deque(map(copy_state, value), maxlen=value.maxlen)
    return deepcopy(value)
