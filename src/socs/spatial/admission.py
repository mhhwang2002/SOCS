"""Build sweep checks for commands in a validated stage order."""

from itertools import chain


def sweep_admission_query(
    index, tasks, sweeps, *, issued, finished, remaining_sweep, occupied_sweeps,
    event_release, flexible_crossing=False,
):
    """Return a candidate and its held sweeps, or None at a closed stage barrier.

    Each task is a (stage, owner, subpath) tuple. The subpath representation and
    the intersection backend belong to the caller. Occupancy includes both
    active reservations and the current bodies of stationary owners.
    """
    stage, owner, _ = tasks[index]
    predecessors = (
        (prior, other, subpath)
        for prior, (prior_stage, other, subpath) in enumerate(tasks)
        if other != owner and prior_stage < stage and prior not in finished
    ) if not flexible_crossing else iter(())
    if not event_release and next(predecessors, None) is not None:
        return None

    reserved = (remaining_sweep(other, subpath) if prior in issued else sweeps[prior]
                for prior, other, subpath in predecessors)
    return sweeps[index], chain(reserved, occupied_sweeps(owner))
