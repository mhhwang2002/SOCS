"""Find minimum joint travel subject to disjoint A/D weld-operation sweeps."""

from argparse import ArgumentParser
from dataclasses import replace
from functools import cache
from itertools import pairwise, product
from math import ceil, degrees, inf, isfinite

from socs.spatial import OBB

from ..MultiArmCell.coupled_rrt import rrt_connect
from .WeldPointPlanner import EDGES, WeldPointPlanner, motion_cost, sweeps_intersect
from .WeldSweptGeometry import WeldPolyhedralSweeper
from .abb_space_time import JOINT_LIMITS
from .door_weld import fixture_obstacles


def opening_pair(reduction):
    def shifted(edge, dz):
        def move(point):
            return (*point[:-1], point[-1] + dz)

        return replace(edge, base=move(edge.base), first=move(edge.first), last=move(edge.last),
                       start_home=move(edge.start_home), end_home=move(edge.end_home))

    half = reduction / 2
    obstacles = []
    for name, box in fixture_obstacles():
        if name in ("B pedestal", "C pedestal"):
            continue
        x, y, z = box.center
        hx, hy, hz = box.half_sizes
        if name in ("sheet top", "A overhead beam"):
            z -= half
        elif name == "sheet bottom":
            z += half
        elif name in ("sheet left", "sheet right"):
            hz -= half
        elif name == "D pedestal":
            z += half / 2
            hz += half / 2
        obstacles.append((name, OBB((x, y, z), box.axes, (hx, hy, hz))))
    arms = tuple(map(WeldPointPlanner, (shifted(EDGES[0], -half), shifted(EDGES[-1], half))))
    for arm in arms:
        arm.obstacles = tuple(obstacles)
    return arms


def ordered_postures(arm, order):
    start, end = arm.homes

    @cache
    def edge_cost(source, target):
        move = arm.link(source, target)
        return motion_cost(move) if move else inf

    @cache
    def shortest(source, domains):
        if not domains:
            return edge_cost(source, end), ()
        best = (inf, ())
        for index, target in enumerate(arm.layers[order[len(order) - len(domains)]]):
            if not domains[0] & (1 << index):
                continue
            cost = edge_cost(source, target)
            if cost == inf:
                continue
            tail_cost, tail = shortest(target, domains[1:])
            if cost + tail_cost < best[0]:
                best = cost + tail_cost, (target, *tail)
        return best

    return start, edge_cost, shortest


def clear_plan(arms, order_pairs):
    """Search all postures for the supplied orders, pruning by a travel lower bound."""
    left, right = arms
    domains = tuple((1 << len(layer)) - 1 for layer in right.layers)
    if any(not layer for arm in arms for layer in arm.layers):
        return None

    @cache
    def compatible(posture, point):
        return sum(1 << i for i, other in enumerate(right.layers[point])
                   if not sweeps_intersect(left.sweep(posture), right.sweep(other)))

    # Build each robot's shortest-path solver once per order.
    order_pairs = tuple(order_pairs)
    solvers = [{order: ordered_postures(arm, order) for order in dict.fromkeys(pair[i] for pair in order_pairs)}
               for i, arm in enumerate(arms)]
    result = None
    best_cost = inf
    for left_order, right_order in order_pairs:
        left_start, left_cost, left_shortest = solvers[0][left_order]
        right_start, _, right_shortest = solvers[1][right_order]
        left_domains = tuple((1 << len(left.layers[point])) - 1 for point in left_order)
        right_domains = tuple(domains[point] for point in right_order)

        def search(source, depth, spent, allowed, chosen):
            nonlocal best_cost, result
            left_bound, _ = left_shortest(source, left_domains[depth:])
            right_bound, right_path = right_shortest(right_start, allowed)
            if spent + left_bound + right_bound >= best_cost:
                return
            if depth == len(left_order):
                best_cost = spent + left_bound + right_bound
                result = best_cost, ((left_order, chosen), (right_order, right_path))
                return
            point = left_order[depth]
            candidates = sorted(left.layers[point], key=lambda posture: (
                left_cost(source, posture) + left_shortest(posture, left_domains[depth + 1:])[0]))
            for posture in candidates:
                cost = left_cost(source, posture)
                if cost == inf:
                    continue
                remaining = tuple(mask & compatible(posture, other)
                                  for mask, other in zip(allowed, right_order, strict=True))
                if all(remaining):
                    search(posture, depth + 1, spent + cost, remaining, (*chosen, posture))

        search(left_start, 0, 0., right_domains, ())
    return result


def transfer_samples(start, end, step):
    segments = max(1, ceil(max(abs(a - b) for a, b in zip(start, end, strict=True)) / step))
    return (start, *(tuple(a + (b - a) * (i / segments)
                           for a, b in zip(start, end, strict=True))
                     for i in range(1, segments)), end)


def repair_transfers(arm, postures, *, step=.02):
    """Certify open-gun legs against static geometry and repair blocked legs with RRT."""
    sweeper = WeldPolyhedralSweeper(arm)

    def edge_free(start, end):
        return all(sweeper.fixture_clear(a, b) for a, b in pairwise(transfer_samples(start, end, step)))

    movements = []
    repaired = []
    for index, (source, target) in enumerate(pairwise((arm.homes[0], *postures, arm.homes[1]))):
        movement = arm.link(source, target)
        if movement and all(edge_free(a, b) for a, b in pairwise(movement)):
            movements.append(movement)
            continue
        try:
            path = rrt_connect(source.joints, target.joints, edge_free, limits=JOINT_LIMITS)
        except (ValueError, RuntimeError) as error:
            raise RuntimeError(f"Robot {arm.edge.name}, transfer {index + 1}: {error}") from error
        sampled = tuple(pose for a, b in pairwise(path) for pose in transfer_samples(a, b, step)[:-1])
        movements.append((*sampled, path[-1]))
        repaired.append(index)
    return tuple(movements), tuple(repaired)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--reduction-mm", type=float, default=10.)
    parser.add_argument("--repair-transfers", action="store_true", help="Repair fixture collisions with RRT.")
    args = parser.parse_args()
    if not isfinite(args.reduction_mm) or not 0 <= args.reduction_mm < 620:
        parser.error("--reduction-mm must be finite and in [0, 620)")
    arms = opening_pair(args.reduction_mm / 1000)
    order_lists = []
    for arm in arms:
        forward = tuple(order for order, _ in arm.order_candidates)
        order_lists.append(tuple(dict.fromkeys((*forward, *(order[::-1] for order in forward)))))
    orders = tuple(product(*order_lists))
    result = clear_plan(arms, orders)
    if result is None:
        print("No disjoint weld-sweep plan for the evaluated order pairs.")
        return 1
    cost, choices = result
    print(f"Opening reduced by {args.reduction_mm:g} mm, {len(orders)} order pairs, "
          f"0 crossing weld sweep pairs, {cost:.6f} rad")
    for arm, (order, postures) in zip(arms, choices, strict=True):
        print(arm.edge.name, tuple(point + 1 for point in order),
              "gun twist (degrees):", tuple(round(degrees(p.twist)) for p in postures))
        if args.repair_transfers:
            try:
                movements, repaired = repair_transfers(arm, postures)
            except RuntimeError as error:
                print(error)
                return 1
            labels = ("home", *(str(point + 1) for point in order), "home")
            print("  RRT transfers:", ", ".join(f"{labels[i]} -> {labels[i + 1]}" for i in repaired) or "none")
            print(f"  Travel after repair: {sum(map(motion_cost, movements)):.6f} rad")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
