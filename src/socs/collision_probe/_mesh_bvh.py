"""Host-side median-split triangle trees with selectable node bounds."""

import numpy as np


def build_trees(meshes, offsets, *, collect_bounds=None, fit_obb=True):
    """Use identical median-split topology and leaf triangles for both trees."""
    nodes, roots, aabb, obb = [], {}, [], []
    for mesh_id, mesh in meshes.items():
        faces = mesh.reshape(-1, 3, 3).astype(np.float64)
        centroids = faces.mean(axis=1)

        def add(indices):
            index = len(nodes)
            nodes.append(None)
            points = faces[indices].reshape(-1, 3)
            low, high = points.min(axis=0), points.max(axis=0)
            if collect_bounds is not None:
                collect_bounds(points, low, high)
            aabb.append(((low + high) / 2, (high - low) / 2))
            if fit_obb:
                centered = points - points.mean(axis=0)
                _, basis = np.linalg.eigh(centered.T @ centered)
                projected = points @ basis
                lo, hi = projected.min(axis=0), projected.max(axis=0)
                obb.append((basis @ ((lo + hi) / 2), (hi - lo) / 2 + 2e-7, basis))
            triangle = -1
            if len(indices) == 1:
                triangle = offsets[mesh_id] + 3 * indices[0]
            else:
                centers = centroids[indices]
                axis = np.ptp(centers, axis=0).argmax()
                ordered = indices[np.argsort(centers[:, axis], kind="stable")]
                middle = len(ordered) // 2
                add(ordered[:middle])
                add(ordered[middle:])
            nodes[index] = (len(nodes), triangle)
            return index

        roots[mesh_id] = add(np.arange(len(faces)))
    return nodes, roots, aabb, obb
