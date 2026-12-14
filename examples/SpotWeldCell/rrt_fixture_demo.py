"""Benchmark RRT-Connect on a single IRB 120 transfer between weld points."""

from argparse import ArgumentParser
from functools import lru_cache
from itertools import product
from json import loads
from math import ceil, radians
from pathlib import Path
from time import perf_counter

from socs.planning import rrt_connect
from socs.planning.rrt_connect import interpolate
from socs.robots.serial_arm.abb_irb120 import JOINT_LIMITS
from socs.spatial import AABB, OBB

from .abb_inspection import tool_down
from .abb_triangle import ASSET, local_link_boxes, robot_boxes, transform


BASE = ((0.0, 0.0, 0.0), 0.0)
START, GOAL = (tool_down(radians(yaw), .43, .24) for yaw in (-35, 35))
FIXTURE = ("Door panel / jig", (.435, 0, .175), (.24, .68, .05))
CLAMPS = {
    "clear": ("Clamp", (.52, .29, .275), (.07, .07, .15)),
    "detour": ("Clamp", (.43, 0, .275), (.09, .09, .15)),
    "blocked": ("Clamp", (.352, .247, .275), (.09, .09, .15)),
}
ANGLE_RESOLUTION = .025


def samples(start, goal, resolution=ANGLE_RESOLUTION):
    count = max(1, ceil(max(abs(b - a) for a, b in zip(start, goal, strict=True)) / resolution))
    return (interpolate(start, goal, index / count) for index in range(count + 1))


class FixtureScene:
    def __init__(self, scenario):
        geometry = loads(ASSET.read_text(encoding="utf-8"))
        self.joints = geometry["joints"]
        self.links = local_link_boxes(geometry)
        self.specs = (FIXTURE, CLAMPS[scenario])
        self.obstacles = tuple(AABB.from_center_size(center, size) for _, center, size in self.specs)
        self.edge_checks = 0
        self.pose_free = lru_cache(maxsize=8192)(self._pose_free)

    def arm(self, angles):
        boxes = robot_boxes(BASE, angles, self.joints, self.links)
        # Reuse the flange frame and model the weld tool with a simple box.
        adapter = boxes[len(self.links)][1]
        center = transform(adapter.center, adapter.axes, (.048, 0, 0))
        tool = OBB(center, adapter.axes, (.056, .027, .026))
        return tuple(box for _, box in boxes[:len(self.links)]) + (tool,)

    def tcp(self, angles):
        tool = self.arm(angles)[-1]
        return transform(tool.center, tool.axes, (tool.half_sizes[0], 0, 0))

    def _pose_free(self, angles):
        return not any(box.intersects(obstacle) for box in self.arm(angles)
                       for obstacle in self.obstacles)

    def edge_free(self, start, goal):
        self.edge_checks += 1
        return all(self.pose_free(angles) for angles in samples(start, goal))


def plan(scene, seed):
    """Return the joint path, planner wall time, and planner edge-check count."""
    scene.edge_checks = 0
    scene.pose_free.cache_clear()
    before = perf_counter()
    path = rrt_connect(START, GOAL, scene.edge_free, limits=JOINT_LIMITS, seed=seed)
    return path, perf_counter() - before, scene.edge_checks


def plot_detour(scene, path, destination):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    def draw_box(axis, box, color, alpha):
        signs = tuple(product((-1, 1), repeat=3))
        corners = {
            sign: transform(box.center, box.axes,
                            tuple(s * half for s, half in zip(sign, box.half_sizes)))
            for sign in signs
        }
        faces = []
        for fixed in range(3):
            for side in (-1, 1):
                face = []
                for first, second in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    sign = [first, second]
                    sign.insert(fixed, side)
                    face.append(corners[tuple(sign)])
                faces.append(face)
        axis.add_collection3d(Poly3DCollection(
            faces, facecolors=color, edgecolors=color, linewidths=.6, alpha=alpha,
        ))

    def draw_trace(axis, poses, color, style):
        coordinates = tuple(zip(*(scene.tcp(pose) for pose in poses)))
        axis.plot(*coordinates, color=color, linestyle=style, linewidth=2.8, zorder=20)

    blue, red, amber, slate = "#1870bb", "#c13440", "#bc641e", "#535d7b"
    direct = tuple(samples(START, GOAL))
    detour = tuple(q for a, b in zip(path, path[1:]) for q in samples(a, b))
    figure = plt.figure(figsize=(12, 6.3), facecolor="#f8fafc")
    figure.text(.06, .92, "ABB IRB 120  |  Weld transfer around a clamp",
                fontsize=22, weight="bold", color="#14233a")
    figure.text(.06, .875, "Same start and goal joint poses  •  Tool-tip traces in workspace coordinates",
                fontsize=11, color="#45546a")
    panels = (
        ((20, -65), "Workcell overview"),
        ((0, 0), "Front projection of tool clearance"),
    )
    for index, ((elevation, azimuth), title) in enumerate(panels, 1):
        axis = figure.add_subplot(1, 2, index, projection="3d", computed_zorder=False)
        axis.set_facecolor("#f8fafc")
        for (_, center, size), color in zip(scene.specs, (slate, amber), strict=True):
            draw_box(axis, OBB(center, ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
                               tuple(side / 2 for side in size)), color, .34)
        if index == 1:
            for box in scene.arm(START):
                draw_box(axis, box, slate, .13)
            for box in scene.arm(GOAL):
                draw_box(axis, box, blue, .085)
        draw_trace(axis, direct, red, "--")
        draw_trace(axis, detour, blue, "-")
        for label, angles in (("A", START), ("B", GOAL)):
            x, y, z = scene.tcp(angles)
            axis.scatter(x, y, z, color="#14233a", s=25, depthshade=False, zorder=21)
            axis.text(x, y, z + .035, label, color="#14233a", weight="bold", zorder=22)
        axis.set(xlim=(-.18, .57), ylim=(-.36, .36), zlim=(0, .69),
                 xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)")
        axis.set_box_aspect((.75, .72, .69))
        axis.view_init(elevation, azimuth)
        if index == 2:
            axis.set_proj_type("ortho")
            axis.set(xticks=[], xlabel="")
        axis.set_title(title, loc="left", fontsize=11, fontweight="bold", color="#14233a")
        axis.tick_params(labelsize=8, pad=0)
    figure.subplots_adjust(left=.05, right=.95, bottom=.14, top=.81, wspace=.09)
    figure.legend(handles=[
        Line2D([], [], color=red, linestyle="--", linewidth=2.5, label="Direct joint interpolation"),
        Line2D([], [], color=blue, linewidth=2.5, label="RRT-Connect detour"),
        Patch(facecolor=amber, alpha=.45, label="Clamp"),
        Patch(facecolor=slate, alpha=.35, label="Panel / jig"),
    ], loc="lower center", bbox_to_anchor=(.5, .07), ncol=4, frameon=False)
    figure.text(.5, .047, "Arm silhouettes show poses A and B. Link, tool and fixture envelopes are simplified.",
                ha="center", fontsize=9, color="#45546a")
    figure.savefig(destination, dpi=170, facecolor=figure.get_facecolor())
    plt.close(figure)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=(*CLAMPS, "all"), default="all")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--plot", type=Path, help="Save a PNG of the detour case (requires matplotlib).")
    args = parser.parse_args()
    if args.plot and args.scenario not in ("detour", "all"):
        parser.error("--plot requires the detour scenario.")

    scenarios = CLAMPS if args.scenario == "all" else (args.scenario,)
    for name in scenarios:
        scene = FixtureScene(name)
        direct = scene.edge_free(START, GOAL)
        if name == "blocked":
            if direct or not scene.pose_free(START) or scene.pose_free(GOAL):
                raise RuntimeError("The blocked scene must have a clear start and an occupied goal.")
            try:
                plan(scene, args.seed)
            except ValueError as error:
                print(f"{name}: goal rejected ({error})")
                continue
            raise RuntimeError("The planner accepted an occupied goal.")

        path, seconds, checks = plan(scene, args.seed)
        if direct != (name == "clear") or (len(path) == 2) != direct:
            raise RuntimeError(f"Unexpected direct-path result in the {name} scenario.")
        if not all(scene.pose_free(q) for a, b in zip(path, path[1:])
                   for q in samples(a, b, resolution=ANGLE_RESOLUTION / 2)):
            raise RuntimeError("The returned path failed finer collision sampling.")
        print(f"{name}: straight joint path {'clear' if direct else 'blocked'}, "
              f"{len(path)} waypoints, {checks} edge checks, {seconds:.3f} s")
        if name == "detour" and args.plot:
            plot_detour(scene, path, args.plot)


if __name__ == "__main__":
    main()
