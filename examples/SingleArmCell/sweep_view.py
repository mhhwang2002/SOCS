"""Compare the active subdivision's OBBs with the complete waypoint sweep."""

from bisect import bisect_right
from itertools import product

from .swept_arm import segment_subsweeps


def sweep_wireframe(parent, sweep, color):
    from panda3d.core import LineSegs, TransparencyAttrib

    signs = tuple(product((-1, 1), repeat=3))
    edges = tuple((a, b) for a in range(8) for b in (a ^ 1, a ^ 2, a ^ 4) if a < b)
    lines = LineSegs("sweep")
    lines.setColor(*color, 1)
    for box in sweep.regions:
        corners = tuple(
            tuple(center + sum(sign * half * axis[coordinate]
                               for sign, half, axis in zip(corner, box.half_sizes, box.axes))
                  for coordinate, center in enumerate(box.center))
            for corner in signs
        )
        for a, b in edges:
            lines.moveTo(*corners[a])
            lines.drawTo(*corners[b])
    node = parent.attachNewNode(lines.create())
    node.setTransparency(TransparencyAttrib.MAlpha)
    node.setDepthWrite(False)
    return node


def add_sweep_display(viewer, trajectory, *, carrying, offset=0.0, color=(0.34, 0.19, 0.73)):
    root = viewer._base.render
    groups = []
    for start, end in zip(trajectory.positions, trajectory.positions[1:]):
        group = root.attachNewNode("waypoint-sweep")
        group.setX(offset)
        group.hide()
        pieces = [sweep_wireframe(group, sweep, color)
                  for sweep in segment_subsweeps(start, end, carrying=carrying)]
        groups.append((group, pieces))

    active = (-1, -1)
    show_full = True

    def refresh():
        index, piece = active
        if index < 0:
            return
        for i, node in enumerate(groups[index][1]):
            if i == piece or show_full:
                node.setAlphaScale(0.92 if i == piece else 0.10)
                node.show()
            else:
                node.hide()

    def display(seconds):
        nonlocal active
        tick = seconds * 1_000_000_000
        index = bisect_right(trajectory.nanoseconds, tick) - 1
        piece = -1
        if 0 <= index < len(groups):
            start, end = trajectory.nanoseconds[index:index + 2]
            count = len(groups[index][1])
            piece = min(count - 1, int((tick - start) / (end - start) * count))
        else:
            index = -1
        if (index, piece) != active:
            if active[0] >= 0:
                groups[active[0]][0].hide()
            active = (index, piece)
            if index >= 0:
                refresh()
                groups[index][0].show()
        return index

    def toggle_full():
        nonlocal show_full
        show_full = not show_full
        refresh()

    return display, toggle_full
