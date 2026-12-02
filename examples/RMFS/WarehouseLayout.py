"""The archived RMFS warehouse geometry, independent of archived controllers."""
from heapq import heappop,heappush
import json
from math import dist,inf
from pathlib import Path


def load_layout(*, home_capacity=10, south_expansion=False):
    data=json.loads(Path(__file__).with_name('warehouse_layout.json').read_text())
    segments=tuple((tuple(a),tuple(b)) for a,b in data['segments'])
    # Keep the original ten-home layout unchanged for the existing experiments.
    # Larger fleets also use side bays; thirty robots require ten extra side spurs.
    if home_capacity > 30:
        raise ValueError('The warehouse fleet supports at most 30 dedicated homes.')
    if home_capacity > 20 or south_expansion:
        segments = list(segments)
        for x, outside in ((0., -3.5), (42., 45.5)):
            for y in (-11., -7., -3.5, 4.5, 8.5):
                junction = (x, y)
                for index, (a, b) in enumerate(segments):
                    if a[0] == b[0] == x and min(a[1], b[1]) < y < max(a[1], b[1]):
                        segments[index:index+1] = [(a, junction), (junction, b)]
                        break
                else:
                    raise ValueError(f'No boundary aisle for home junction {junction}')
                segments.append((junction, (outside, y)))
        segments = tuple(segments)
    racks={tuple(r['cell']):tuple(r['position']) for r in data['racks']}
    stations={r['name']:tuple(r['position']) for r in data['workstations']}
    if south_expansion:
        segments, homes = expand_south(segments, stations)
    else:
        homes = None
    points=sorted({p for edge in segments for p in edge})
    adjacency={p:[] for p in points}
    for a,b in segments:adjacency[a].append(b);adjacency[b].append(a)
    bottom = min(p[1] for p in points)
    if homes is None:
        homes = sorted((p for p in points if p[1] == bottom and len(adjacency[p]) == 1), key=repr)
        if home_capacity > 10:
            homes += sorted((p for p in points if p[0] in (-3.5,45.5) and len(adjacency[p]) == 1), key=repr)
    return dict(control_points={p:p for p in points},segments=segments,
                adjacency={p:tuple(sorted(v)) for p,v in adjacency.items()},
                extent=max(max(p[k] for p in points)-min(p[k] for p in points) for k in (0,1)),
                warehouse_racks=racks,warehouse_stations=stations,
                warehouse_empty_cells=(),rack_size=(1.5,1.5),warehouse_homes=tuple(homes))


def split_aisle(segments, junction):
    if any(junction in edge for edge in segments):
        return
    for i, (a, b) in enumerate(segments):
        if ((a[0] == b[0] == junction[0] and min(a[1], b[1]) < junction[1] < max(a[1], b[1]))
                or (a[1] == b[1] == junction[1] and min(a[0], b[0]) < junction[0] < max(a[0], b[0]))):
            segments[i:i+1] = [(a, junction), (junction, b)]
            return
    raise ValueError(f'No aisle at {junction}')


def expand_south(base_segments, stations):
    """Add mirrored north/south picking bays and east/west parking."""
    original_stations = set(stations.values())
    segments = [(a, b) for a, b in base_segments if min(a[1], b[1]) > -19.5
                and a not in original_stations and b not in original_stations]
    for x, _ in original_stations:
        junction = (x, 15.)
        joined = [edge for edge in segments if junction in edge]
        if len(joined) == 2 and all(a[1] == b[1] == 15. for a, b in joined):
            for edge in joined:
                segments.remove(edge)
            segments.append(tuple(p for edge in joined for p in edge if p != junction))
    stations.clear()
    sides = []
    for boundary_x, home_x in ((0., -3.5), (42., 45.5)):
        # Boundary lanes for the picking areas do not lead straight into storage.
        rack_entries = {a[1] for a, b in segments if a[1] == b[1] and -16. < a[1] < 15.
                        and min(a[0], b[0]) >= 0. and max(a[0], b[0]) <= 42.
                        and boundary_x in (a[0], b[0])}
        segments = [(a, b) for a, b in segments if a[0] != home_x and b[0] != home_x]
        homes = [(home_x, y) for y in sorted(rack_entries)]
        segments.extend(((boundary_x, y), (home_x, y)) for _, y in homes)
        sides.append(homes)

    # Both picking areas use the same x coordinates, mirrored around y = -0.5.
    connections = (0., 2., 7.725, 9.925, 15.725, 17.925, 23.725, 25.925, 31.725, 33.925, 40., 42.)
    for first, boundary, direction in ((1, 15., 1), (13, -16., -1)):
        inner_y = boundary + 2.5 * direction
        outer_y = boundary + 5. * direction
        station_y = boundary + 8.5 * direction
        inner_lane = [(x, inner_y) for x in connections]
        outer_lane = [(x, outer_y) for x in connections]
        segments.extend(zip(inner_lane, inner_lane[1:]))
        segments.extend(zip(outer_lane, outer_lane[1:]))
        for x in connections:
            split_aisle(segments, (x, boundary))
            segments.extend((((x, boundary), (x, inner_y)), ((x, inner_y), (x, outer_y))))
        for index, x in enumerate(connections, start=first):
            station = (x, station_y)
            stations[f'W{index:02}'] = station
            segments.append(((x, outer_y), station))
    homes = [home for pair in zip(*sides, strict=True) for home in pair]
    return tuple(segments), homes


def shortest_route(layout,start,goal,blocked=()):
    """Weighted A* on the given aisle graph; no runtime route optimization."""
    blocked=set(blocked)-{start,goal}
    costs={start:0.};previous={};queue=[(dist(start,goal),0.,start)]
    while queue:
        _,cost,node=heappop(queue)
        if cost!=costs[node]:continue
        if node==goal:
            route=[goal]
            while route[-1]!=start:route.append(previous[route[-1]])
            return tuple(reversed(route))
        for point in layout['adjacency'][node]:
            if point in blocked:continue
            value=cost+dist(node,point)
            if value<costs.get(point,inf):
                costs[point]=value;previous[point]=node
                heappush(queue,(value+dist(point,goal),value,point))
    raise ValueError('No aisle route between the requested endpoints.')
