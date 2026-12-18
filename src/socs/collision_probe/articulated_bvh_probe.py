"""A CUDA link hierarchy above the per-mesh AABB trees."""

import cupy as cp
import numpy as np

from .cuda_probe import CudaCollisionProbe


class ArticulatedBVHCollisionProbe(CudaCollisionProbe):
    """Refit per-robot AABBs and narrow-test only overlapping link pairs."""

    def __init__(self, scene, **options):
        if options.get("bvh_bounds", "aabb") != "aabb":
            raise ValueError("ArticulatedBVHCollisionProbe uses AABB bounds.")
        super().__init__(scene, **options)
        self._groups = [robot["links"] for robot in scene["robots"] if robot["links"]]
        self._groups.extend([obstacle] for obstacle in scene["obstacles"])
        self._hierarchy = None

    def _prepare_meshes(self):
        super()._prepare_meshes()
        if self._hierarchy is not None:
            return

        item_by_node, parents, escape, spans = [], [], [], []
        group_by_item = {}
        for group, links in enumerate(self._groups):
            start = len(item_by_node)
            children = {link["id"]: [] for link in links}
            roots = []
            for link in links:
                parent = link.get("parent")
                (children[parent] if parent in children else roots).append(link["id"])
                group_by_item[self._indices[link["id"]]] = group

            # A synthetic root also covers robots with more than one collision root.
            def visit(name, parent, descendants):
                node = len(item_by_node)
                item_by_node.append(-1 if name is None else self._indices[name])
                parents.append(parent)
                escape.append(0)
                for child in descendants:
                    visit(child, node, children[child])
                escape[node] = len(item_by_node)

            visit(None, -1, roots)
            if len(item_by_node) - start != len(links) + 1:
                raise ValueError("Collision link hierarchy contains a parent cycle.")
            spans.append((start, len(item_by_node)))

        item_count = len(self._indices)
        pair_ids = np.full((item_count, item_count), -1, dtype=np.int32)
        group_pairs = set()
        for k, (a, b) in enumerate(self._pair_items):
            pair_ids[a, b] = pair_ids[b, a] = k
            group_pairs.add(tuple(sorted((group_by_item[a], group_by_item[b]))))
        self._hierarchy = tuple(cp.asarray(values, dtype=np.int32) for values in
                                (item_by_node, parents, escape, spans, sorted(group_pairs), pair_ids))

    def _collect_pairs(self, count, own, active, active_count):
        item_by_node, parents, escape, spans, group_pairs, pair_ids = self._hierarchy
        items, nodes, pairs = len(self._indices), len(item_by_node), len(self._pairs)
        threads = self.collision_block_dim
        subtree = cp.empty((count, nodes, 2, 3), dtype=np.float32)
        self._module.get_function("refit_hierarchy")(
            self._grid(count * len(spans), threads), (threads,),
            (own, item_by_node, parents, spans, *map(np.int32, (count, items, nodes, len(spans))), subtree),
        )
        self._module.get_function("hierarchy_pairs")(
            self._grid(count * len(group_pairs), threads), (threads,),
            (own, subtree, item_by_node, escape, spans, group_pairs, pair_ids,
             *map(np.int32, (count, nodes, len(group_pairs), items, pairs)), active, active_count),
        )
