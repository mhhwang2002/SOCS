"""Four two-robot fixtures for swept-volume interference and deadlock recovery."""

from argparse import ArgumentParser
from dataclasses import dataclass
from itertools import pairwise
from importlib.util import find_spec
from json import dumps
from time import perf_counter

from socs.spatial.regions import AABB


HALF_SIZE = 0.12


@dataclass(frozen=True)
class Scenario:
    name: str
    nominal: tuple
    endpoint_bits: tuple
    solution: tuple
    precedence: str
    lanes: tuple = ()


def serial(first, second, *, a_first):
    a, goal_a = first
    b, goal_b = second
    middle = (goal_a, b) if a_first else (a, goal_b)
    return ((a, b), middle, (goal_a, goal_b))


def scenarios():
    a, b = ((-2., 0.), (2., 0.)), ((0., -2.), (0., 2.))
    crossing = Scenario("interior_crossing", (a, b), (0, 0, 0, 0),
                        serial(a, b, a_first=True), "Either robot")
    a, b = ((0., 0.), (0., .5)), ((-.5, 0.), (2., 0.))
    start = Scenario("start_interference", (a, b), (1, 0, 0, 0),
                     serial(a, b, a_first=True), "A clears its start before B crosses")
    a, b = ((0., .5), (0., 0.)), ((-2., 0.), (.5, 0.))
    goal = Scenario("goal_interference", (a, b), (0, 1, 0, 0),
                    serial(a, b, a_first=False), "B crosses before A settles at its goal")
    a, b = ((-2., 0.), (1., 0.)), ((2., 0.), (-1., 0.))
    bypass = (
        (a[0], b[0]), ((-1.5, 0.), b[0]), ((-1.5, 1.), b[0]),
        ((0., 1.), b[0]), ((0., 1.), b[1]), ((1.5, 1.), b[1]),
        ((1.5, 0.), b[1]), (a[1], b[1]),
    )
    # Centerlines of the free lanes. The straight physical corridor is 0.40 m wide.
    lanes = (((-2., 0.), (2., 0.)), ((-1.5, 0.), (-1.5, 1.)),
             ((-1.5, 1.), (1.5, 1.)), ((1.5, 1.), (1.5, 0.)))
    deadlock = Scenario("mutual_goal_detour", (a, b), (0, 1, 0, 1), bypass,
                        "A waits in the bypass while B passes", lanes)
    return crossing, start, goal, deadlock


def swept_box(start, end):
    if all(a != b for a, b in zip(start, end, strict=True)):
        raise ValueError("Fixture routes use axis-aligned segments.")
    return AABB(tuple(min(a, b)-HALF_SIZE for a, b in zip(start, end, strict=True)),
                tuple(max(a, b)+HALF_SIZE for a, b in zip(start, end, strict=True)))


def moving_boxes_intersect(begin, end):
    """Continuous separating-interval test for translating, axis-aligned squares."""
    first, last = 0., 1.
    for a0, b0, a1, b1 in zip(*begin, *end, strict=True):
        offset = a0 - b0
        velocity = (a1 - b1) - offset
        if not velocity:
            if abs(offset) > 2*HALF_SIZE:
                return False
            continue
        u, v = sorted(((-2*HALF_SIZE-offset)/velocity, (2*HALF_SIZE-offset)/velocity))
        first, last = max(first, u), min(last, v)
        if first > last:
            return False
    return True


def on_lane(start, end, lane):
    lower, upper = (tuple(fn(a, b) for a, b in zip(*lane, strict=True)) for fn in (min, max))
    return all(all(lo <= x <= hi for x, lo, hi in zip(point, lower, upper, strict=True))
               for point in (start, end))


class PlanarBoxSweeper:
    bounds = "26-dop"

    def __init__(self):
        import cupy as cp
        import numpy as np

        from socs.spatial.polyhedral_sweep import DIRECTIONS

        self._cp = cp
        self._np = np
        self._directions = np.asarray(DIRECTIONS)
        self._radius = HALF_SIZE * np.abs(self._directions).sum(axis=1)

    def compute(self, path):
        np = self._np
        projections = np.asarray(path) @ self._directions[:, :2].T
        lower = np.minimum(projections[:-1], projections[1:]) - self._radius
        upper = np.maximum(projections[:-1], projections[1:]) + self._radius
        return self._cp.asarray(np.stack((lower, upper), axis=-1)[:, None, :, :])

    def bounds_for_box(self, box):
        np = self._np
        lower, upper = np.asarray((*box.lower, -HALF_SIZE)), np.asarray((*box.upper, HALF_SIZE))
        center, half = (lower+upper)/2, (upper-lower)/2
        midpoint, radius = self._directions @ center, np.abs(self._directions) @ half
        return self._cp.asarray(np.stack((midpoint-radius, midpoint+radius), axis=-1)[None, None, :, :])


def gpu_overlap():
    from socs.spatial.cuda_swept_bvh import CudaSweptBVH

    engine = CudaSweptBVH()
    sweeper = PlanarBoxSweeper()

    def overlap(a, b):
        return engine.query(engine.build(sweeper.bounds_for_box(a)),
                            engine.build(sweeper.bounds_for_box(b))).intersects

    return overlap


def lane_regions(scenario):
    # Shrink the physical free space by the half width of a robot.
    margin = 0.40/2-HALF_SIZE
    return tuple(AABB(tuple(min(a,b)-margin for a,b in zip(start,end,strict=True)),
                      tuple(max(a,b)+margin for a,b in zip(start,end,strict=True)))
                 for start, end in scenario.lanes)


def lane_segment_free(start, end, regions):
    """Check that the full center segment is covered by the union of lane regions."""
    intervals = []
    for box in regions:
        lo, hi = 0., 1.
        for a, b, lower, upper in zip(start, end, box.lower, box.upper, strict=True):
            if b == a:
                if not lower <= a <= upper:
                    break
                continue
            left, right = sorted(((lower-a)/(b-a), (upper-a)/(b-a)))
            lo, hi = max(lo, left), min(hi, right)
            if lo > hi:
                break
        else:
            intervals.append((lo, hi))
    covered = 0.
    for start_u, end_u in sorted(intervals):
        if start_u > covered:
            break
        covered = max(covered, end_u)
    return covered >= 1.


def plan(scenario, *, seed, iterations):
    from socs.planning import UntimedMultiRobotRRTConnect
    from socs.spatial.cuda_swept_bvh import CudaSweptBVH

    regions = lane_regions(scenario)

    class PlanarSceneProbe:
        def check_joint_batch(self, poses):
            return [
                [("robot", "wall")] if regions and not all(
                    lane_segment_free(p, p, regions) for p in (q[:2], q[2:])
                ) else []
                for q in poses
            ]

    class LanePlanner(UntimedMultiRobotRRTConnect):
        def edges_free(self, edges, *, deadline=None):
            edges = tuple(edges)
            if not regions:
                return super().edges_free(edges, deadline=deadline)
            eligible = [i for i, (a,b) in enumerate(edges)
                        if lane_segment_free(a[:2], b[:2], regions)
                        and lane_segment_free(a[2:], b[2:], regions)]
            verdicts = super().edges_free((edges[i] for i in eligible), deadline=deadline)
            result = [False]*len(edges)
            for index, free in zip(eligible, verdicts, strict=True):
                result[index] = free
            return tuple(result)

    sweeper = PlanarBoxSweeper()
    planner = LanePlanner(PlanarSceneProbe(), limits=((-2.1,2.1), (-2.1,2.1))*2,
                          robot_coordinates=((0,1),(2,3)), sweepers=(sweeper,sweeper),
                          svh=CudaSweptBVH(), batch_size=8, connect_steps=32, step=.4)
    a,b = scenario.nominal
    start, goal = (*a[0],*b[0]), (*a[1],*b[1])

    def sample_target(rng):
        def point():
            left, right = rng.choice(scenario.lanes)
            fraction = rng.choice((0., 1., rng.random()))
            return tuple(a+fraction*(b-a) for a,b in zip(left,right,strict=True))
        return (*point(), *point())

    assert planner.edges_free(((start,start), (goal,goal), (start,goal))) == (True,True,False)
    before = perf_counter()
    path = planner.solve(start, goal, seed=seed, iterations=iterations, shortcut_path=False,
                         sample_target=sample_target if regions else None)
    elapsed = perf_counter() - before
    joint_path = tuple((q[:2], q[2:]) for q in path)
    assert joint_path[0] == (a[0],b[0]) and joint_path[-1] == (a[1],b[1])
    assert all(not moving_boxes_intersect(begin,end) for begin,end in pairwise(joint_path))
    assert all(planner.edges_free(pairwise(path)))
    bypass = any(max(q[1],q[3]) > .40/2-HALF_SIZE for q in path) if regions else None
    if regions:
        assert bypass
    changes = [(u[:2] != v[:2],u[2:] != v[2:]) for u,v in pairwise(path)]
    return {"seed": seed, "planning_ms": elapsed*1000, "edges": len(path)-1,
            "both_move": changes.count((True,True)), "a_only": changes.count((True,False)),
            "b_only": changes.count((False,True)), "uses_bypass": bypass,
            "verified": True, "path": joint_path}


def verify(scenario, overlap):
    a, b = scenario.nominal
    full_a, full_b = swept_box(*a), swept_box(*b)
    bits = tuple(int(overlap(swept_box(point, point), other))
                 for path, other in ((a, full_b), (b, full_a)) for point in path)
    assert bits == scenario.endpoint_bits and overlap(full_a, full_b)
    assert not moving_boxes_intersect((a[0], b[0]), (a[0], b[0]))
    assert not moving_boxes_intersect((a[1], b[1]), (a[1], b[1]))
    assert moving_boxes_intersect((a[0], b[0]), (a[1], b[1]))
    assert scenario.solution[0] == (a[0], b[0]) and scenario.solution[-1] == (a[1], b[1])
    for begin, end in pairwise(scenario.solution):
        assert not moving_boxes_intersect(begin, end)
        assert not overlap(swept_box(begin[0], end[0]), swept_box(begin[1], end[1]))
        if scenario.lanes:
            assert all(any(on_lane(start, goal, lane) for lane in scenario.lanes)
                       for start, goal in zip(begin, end, strict=True))
    if scenario.name == "interior_crossing":
        assert not any(moving_boxes_intersect(begin, end)
                       for begin, end in pairwise(serial(a, b, a_first=False)))
    if scenario.name in ("start_interference", "goal_interference"):
        assert any(moving_boxes_intersect(begin, end) for begin, end in pairwise(
            serial(a, b, a_first=scenario.name == "goal_interference")
        ))
        reversed_bits = tuple(int(overlap(swept_box(point, point), other))
                              for path, other in ((b, full_a), (a, full_b)) for point in path)
        assert reversed_bits == (*bits[2:], *bits[:2])
        reversed_solution = [(b_pos, a_pos) for a_pos, b_pos in scenario.solution]
        assert all(not moving_boxes_intersect(begin, end)
                   for begin, end in pairwise(reversed_solution))
    if scenario.lanes:
        assert a[0][0] < b[0][0] and a[1][0] > b[1][0]
        assert 2 * (2*HALF_SIZE) > 0.40
    return {"case": scenario.name, "endpoint_bits": bits, "direct_collision": True,
            "reference_edges": len(scenario.solution)-1, "reference_valid": True,
            "precedence": scenario.precedence}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--cuda", action="store_true", help="Check 26-DOP pairs with CUDA SVH.")
    parser.add_argument("--plan", action="store_true", help="Run the Untimed planner with CUDA SVH.")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--iterations", type=int, default=2500)
    args = parser.parse_args()
    if (args.cuda or args.plan) and find_spec("cupy") is None:
        parser.error("CUDA SVH requires CuPy. Activate the CUDA Python environment or install the collision-cuda extra.")
    overlap = gpu_overlap() if args.cuda else AABB.intersects
    rows = []
    for scene in scenarios():
        row = verify(scene, overlap)
        if args.plan:
            row["planner"] = plan(scene, seed=args.seed, iterations=args.iterations)
        rows.append(row)
    print(dumps(rows, indent=2))


if __name__ == "__main__":
    main()
