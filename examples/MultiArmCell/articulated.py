"""Two schematic arms sharing space, with reservations from joint trajectories."""

from pathlib import Path

from socs.path_geometry import OBB, Sweep

from examples.SingleArmCell.cell_geometry import ARM_OFFSETS
from examples.SingleArmCell.swept_arm import segment_subsweeps, segment_sweep, waypoint_sweeps
from examples.SingleArmCell.trajectory import JointTrajectory, load_trajectory


def arm_trajectories(paths=None):
    if paths is not None:
        return {name: (load_trajectory(path), ARM_OFFSETS[name]) for name, path in paths.items()}
    source = Path(__file__).resolve().parents[1] / "SingleArmCell" / "transfer_trajectory.json"
    arm_a = load_trajectory(source)
    arm_b = JointTrajectory((0, arm_a.nanoseconds[-1]), (arm_a.positions[0], arm_a.positions[-1]))
    # B's final approach crosses the space A occupies on its first leg.
    return {name: (trajectory, ARM_OFFSETS[name]) for name, trajectory in (("A", arm_a), ("B", arm_b))}


def arm_reservations(arms=None):
    sweeps, occupancy = {}, {}
    for name, (trajectory, offset) in (arms if arms is not None else arm_trajectories()).items():
        sweeps[name] = tuple(translate(sweep, offset)
                             for sweep in waypoint_sweeps(trajectory, carrying=True))
        occupancy[name] = tuple(
            translate(segment_sweep(point, point, carrying=True), offset)
            for point in trajectory.positions
        )
    return sweeps, occupancy


def translate(sweep, offset):
    return Sweep(3, tuple(OBB((box.center[0] + offset, *box.center[1:]),
                              box.axes, box.half_sizes) for box in sweep.regions))


def arm_subsweeps(arms=None):
    subdivisions = {}
    for name, (trajectory, offset) in (arms if arms is not None else arm_trajectories()).items():
        subdivisions[name] = tuple(
            tuple(translate(piece, offset) for piece in segment_subsweeps(a, b, carrying=True))
            for a, b in zip(trajectory.positions, trajectory.positions[1:])
        )
    return subdivisions


def sweep_conflicts(sweeps, occupancy, arms=None):
    """Last conflicting subdivision of each route for every fixed candidate."""
    subdivisions = arm_subsweeps(arms)
    counts = {name: tuple(map(len, pieces)) for name, pieces in subdivisions.items()}
    last = {}
    stopped = {}
    for candidate, candidate_sweeps in sweeps.items():
        for other, segments in subdivisions.items():
            if candidate == other:
                continue
            last[candidate, other] = next((
                (index, piece)
                for index in reversed(range(len(segments)))
                for piece in reversed(range(len(segments[index])))
                if any(sweep.intersects(segments[index][piece]) for sweep in candidate_sweeps)
            ), None)
            stopped[candidate, other] = tuple(
                any(sweep.intersects(pose) for sweep in candidate_sweeps) for pose in occupancy[other]
            )
    return counts, last, stopped
