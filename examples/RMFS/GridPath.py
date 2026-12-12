"""Compatibility imports for the mobile robot package."""

from socs.robots.mobile.grid import (
    ADJACENCY as ADJACENCY,
    ARCS as ARCS,
    CONTROL_POINTS as CONTROL_POINTS,
    POINTS_PER_AXIS as POINTS_PER_AXIS,
    SEGMENTS as SEGMENTS,
    SPACING_M as SPACING_M,
    make_grid as make_grid,
)


if __name__ == "__main__":
    print(f"Control points: {len(CONTROL_POINTS)} ({POINTS_PER_AXIS} x {POINTS_PER_AXIS})")
    print(f"Segments: {len(SEGMENTS)}, directed arcs: {len(ARCS)}")
    last = POINTS_PER_AXIS - 1
    print(f"Spacing: {SPACING_M} m, extent: {CONTROL_POINTS[last, last]} m")
