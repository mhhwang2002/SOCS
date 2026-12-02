"""Minimum-cost dispatch through layers of unit-capacity resources."""

from collections import deque
from math import inf


def match_layers(first, links, *, strict_prefix=True):
    """Match the longest feasible prefix of first, then minimize total cost.

    Each link list connects consecutive layers with (left, right, cost) triples.
    Returned paths contain one resource from each layer.
    """
    source, sink = object(), object()
    graph = {source: [], sink: []}
    transitions = {}

    def edge(start, end, cost):
        forward = [end, cost, 1, None]
        reverse = [start, -cost, 0, forward]
        forward[3] = reverse
        graph.setdefault(start, []).append(forward)
        graph.setdefault(end, []).append(reverse)
        return forward

    nodes = {}
    for layer, group in enumerate(links):
        for left, right, cost in group:
            start, end = (layer, left), (layer + 1, right)
            nodes[start] = nodes[end] = None
            transitions.setdefault(start, []).append((end, edge((*start, 1), (*end, 0), cost)))
    for layer, key in nodes:
        edge((layer, key, 0), (layer, key, 1), 0.)
        if layer == len(links):
            edge((layer, key, 1), sink, 0.)

    matched = []
    for key in first:
        entry = edge(source, (0, key, 0), 0.)
        distances, previous = {source: 0.}, {}
        queue, queued = deque([source]), {source}
        while queue:
            node = queue.popleft()
            queued.remove(node)
            for arc in graph[node]:
                end, cost, capacity, _ = arc
                value = distances[node] + cost
                if not capacity or end is source or value >= distances.get(end, inf) - 1e-9:
                    continue
                distances[end] = value
                previous[end] = node, arc
                if end is not sink and end not in queued:
                    queue.append(end)
                    queued.add(end)
        if sink not in previous:
            entry[2] = 0
            if strict_prefix:
                break
            continue
        node = sink
        while node is not source:
            node, arc = previous[node]
            arc[2] = 0
            arc[3][2] = 1
        matched.append(key)

    paths = []
    for key in matched:
        node, path = (0, key), [key]
        for _ in links:
            node = next(end for end, arc in transitions[node] if not arc[2])
            path.append(node[1])
        paths.append(tuple(path))
    return paths
