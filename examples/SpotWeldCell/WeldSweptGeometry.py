"""Build polyhedral sweeps from the weld cell's link and gun geometry."""

from functools import cache
from math import hypot

from socs.spatial.polyhedral_sweep import SweptPart, box_intervals, enclose_endpoints, parts_may_intersect

from .door_weld import ELECTRODE_TIPS, door_gun, pose_boxes


class WeldPolyhedralSweeper:
    """Enclose linear joint/aperture interpolation with per-body polyhedra."""

    def __init__(self, arm, *, parked=()):
        self.arm = arm
        self.boxes = cache(self._boxes)
        self.intervals = cache(self._intervals)
        self.fixture_clear = cache(self._fixture_clear)
        self.parts = (*[name for name, _, _ in arm.links], *[name for name, *_ in door_gun(0)])
        parked_boxes = (("parked robot", box) for sweep in parked for box in sweep.regions)
        self.fixtures = tuple((name, SweptPart(box_intervals(box), box, box, 0.))
                              for name, box in (*arm.obstacles, *parked_boxes))
        offsets = tuple(hypot(*offset) for offset, _ in arm.joints)
        self.radii = [(depth, sum(offsets[:depth]) + self.corner_radius(center, size), 0.)
                      for depth, (_, center, size) in enumerate(arm.links)]
        scale = arm.edge.scale * arm.edge.gun_scale
        for (_, c0, size, _), (_, c1, _, _) in zip(door_gun(0), door_gun(1), strict=True):
            radius = sum(offsets) + scale * max(self.corner_radius(c0, size), self.corner_radius(c1, size))
            stroke = scale * hypot(*(a - b for a, b in zip(c0, c1, strict=True)))
            self.radii.append((len(offsets), radius, stroke))

    @staticmethod
    def corner_radius(center, size):
        return hypot(*(abs(c) + length / 2 for c, length in zip(center, size, strict=True)))

    def _boxes(self, joints, closure):
        return tuple(box for _, box in pose_boxes(
            self.arm.edge, joints, closure, self.arm.joints, self.arm.links))

    def _intervals(self, joints, closure):
        return tuple(map(box_intervals, self.boxes(joints, closure)))

    def segment(self, start, end, closure_start=0., closure_end=0.):
        angular_travel = [0.]
        for a, b in zip(start, end, strict=True):
            angular_travel.append(angular_travel[-1] + abs(a - b))
        stroke_fraction = abs(closure_start - closure_end)

        def padding(depth, radius, stroke):
            # Vertex trajectories are sums of products of rotation matrices
            # acting on fixed offsets and one affine jaw translation. Bound
            # their second derivative in normalized segment progress, then
            # bound the deviation from the endpoint chord by max |p''| / 8.
            angle = angular_travel[depth]
            return (radius * angle**2 + 2 * angle * stroke * stroke_fraction) / 8 + 1e-10

        margins = (padding(*shape) for shape in self.radii)
        return tuple(SweptPart(enclose_endpoints(a, b, margin), first, last, margin)
                     for a, b, first, last, margin in zip(self.intervals(start, closure_start),
                                                         self.intervals(end, closure_end),
                                                         self.boxes(start, closure_start),
                                                         self.boxes(end, closure_end), margins, strict=True))

    def _fixture_clear(self, start, end, closure_start=0., closure_end=0., *, welding=False, depth=0):
        for name, moving in zip(self.parts, self.segment(start, end, closure_start, closure_end), strict=True):
            for label, fixed in self.fixtures:
                if name == "link 0" and label.startswith(f"{self.arm.edge.name} "):
                    continue  # The fixed base is attached to its own mount.
                if welding and name in ELECTRODE_TIPS and label == f"sheet {self.arm.edge.side}":
                    continue  # Intended electrode contact on this weld face.
                if not parts_may_intersect(moving, fixed):
                    continue
                if depth >= 7 or moving.first.intersects(fixed.first) or moving.last.intersects(fixed.first):
                    return False
                midpoint = tuple((a + b) / 2 for a, b in zip(start, end, strict=True))
                closure = (closure_start + closure_end) / 2
                return (self.fixture_clear(start, midpoint, closure_start, closure, welding=welding, depth=depth + 1)
                        and self.fixture_clear(midpoint, end, closure, closure_end, welding=welding, depth=depth + 1))
        return True
