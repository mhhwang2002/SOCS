"""Four-robot, single-sided spot welding layout and motion preview."""

from argparse import ArgumentParser
from dataclasses import dataclass
from json import loads
from math import atan2, hypot
from pathlib import Path

from socs.spatial import OBB
from socs.visual3D.panda_viewer import Panda3DViewer
from socs.visualization.state import VisualStateBuffer

from .abb_inspection import tool_down
from .abb_panda import ASSET, FLEET_COLORS, build_robot, pose_robot
from .abb_space_time import within_limits

STEEL = (.31, .37, .42, 1)
BODY = (.21, .36, .58, 1)
FRAME = (.13, .56, .40, 1)
COPPER = (.94, .55, .19, 1)
GAP = .035
TCP = .174
LIFT = .065
AXES = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
WELD_OFFSETS = (-.0875, -.0625, -.0375, -.0125, .0125, .0375, .0625, .0875)
ELECTRODE_TIPS = frozenset(("fixed tip", "moving tip"))
MOVING_ELECTRODE = frozenset(("moving electrode", "moving tip"))
GUN = (
    ("adapter", (.012, 0, 0), (.024, .062, .062), STEEL),
    ("drive", (.039, 0, .026), (.050, .064, .079), FRAME),
    ("frame bridge", (.069, 0, 0), (.028, .046, .134), FRAME),
    ("fixed arm", (.120, 0, -.054), (.096, .034, .026), FRAME),
    ("actuator arm", (.117, 0, .056), (.091, .036, .031), FRAME),
    ("fixed electrode", (TCP, 0, -.031), (.021, .022, .044), COPPER),
    ("fixed tip", (TCP, 0, -.005), (.021, .022, .008), COPPER),
    ("moving electrode", (TCP, 0, .021), (.021, .022, .024), COPPER),
    ("moving tip", (TCP, 0, .005), (.021, .022, .008), COPPER),
)


def electrode_travel(closure):
    return GAP * (1 - closure)


def gun_parts(closure):
    """Return component boxes in the flange frame, with the electrode in position."""
    for name, (x, y, z), size, color in GUN:
        travel = electrode_travel(closure) if name in MOVING_ELECTRODE else 0
        yield name, (x, y, z + travel), size, color


def gun_obbs(closure):
    """Return one flange-local OBB per solid part, leaving the jaw opening free."""
    return tuple(OBB(center, AXES, tuple(length / 2 for length in size))
                 for _, center, size, _ in gun_parts(closure))


def gun_collision_pairs(station, time, surfaces):
    """Yield flange-local gun OBBs paired with workpiece surface IDs.

    A weld patch has ID (robot name, weld point index). Give all other
    surfaces distinct IDs. Transform the gun OBBs to world space before
    testing the yielded pairs.
    """
    _, closure, _, active_point = sample(station, time)
    weld_patch = (station.name, active_point) if active_point is not None else None
    surfaces = tuple(surfaces)
    for (part, _, _, _), bounds in zip(GUN, gun_obbs(closure), strict=True):
        for surface in surfaces:
            if weld_patch is not None and surface == weld_patch and part in ELECTRODE_TIPS:
                continue
            yield part, bounds, surface


@dataclass(frozen=True)
class Station:
    name: str
    x: float
    y: float
    pedestal: float
    seam: float
    offset: float
    scale: float = 1.0
    return_bias: float = 0.0

    @property
    def task_points(self):
        """Home departure, eight weld TCP targets, and home arrival."""
        home = (self.x, 0., self.seam + LIFT)
        welds = tuple((self.x + dx, 0., self.seam) for dx in WELD_OFFSETS)
        return (home, *welds, home)

    def pose(self, point_x, lift):
        dx = point_x - self.x
        yaw = atan2(-dx, -self.y)
        # tool_down assumes a 120 mm flange-to-tip distance.
        joints = tool_down(yaw, hypot(dx, self.y) / self.scale,
                           (self.seam + lift - self.pedestal) / self.scale + TCP - .120)
        if not within_limits(joints):
            raise ValueError(f"Robot {self.name} cannot reach its seam.")
        return joints


STATIONS = (
    Station("A", -.68, -.41, .28, .66, .00, scale=1.12),
    Station("B", -.18, -.30, .00, .41, .06, return_bias=.15),
    Station("C", .18, -.41, .28, .66, .13, scale=1.12, return_bias=-.15),
    Station("D", .68, -.30, .00, .41, .20),
)
CYCLE = 2.6
TRANSFER_TIME = .7
START_OFFSET = max(station.offset for station in STATIONS)


def smooth(value):
    return value * value * (3 - 2 * value)


def sample(station, time):
    """Run one job from home through the welds and back to home."""
    home, *welds, _ = station.task_points
    elapsed = time - (START_OFFSET - station.offset)
    end_welds = len(welds) * CYCLE
    if elapsed <= 0 or elapsed >= end_welds + TRANSFER_TIME:
        return station.pose(home[0], LIFT), 0., "Home", None
    if elapsed >= end_welds:
        alpha = smooth((elapsed - end_welds) / TRANSFER_TIME)
        x = welds[-1][0] + (home[0] - welds[-1][0]) * alpha
        # The return to home passes through the shared clearance near the cell center.
        x += station.return_bias * 4 * alpha * (1 - alpha)
        return station.pose(x, LIFT), 0., "Return home", None
    index, phase = divmod(elapsed, CYCLE)
    target = welds[int(index)][0]
    if phase < TRANSFER_TIME:
        alpha = smooth(phase / TRANSFER_TIME)
        start = welds[int(index) - 1][0] if index else home[0]
        x = start + (target - start) * alpha
        return station.pose(x, LIFT), 0., "Transfer", None
    if phase < 1.2:
        return station.pose(target, LIFT * (1 - smooth((phase - .7) / .5))), 0., "Approach", None
    if phase < 1.45:
        return station.pose(target, 0), smooth((phase - 1.2) / .25), "Close", int(index)
    if phase < 1.75:
        return station.pose(target, 0), 1., "Weld", int(index)
    if phase < 2.0:
        return station.pose(target, 0), 1 - smooth((phase - 1.75) / .25), "Open", int(index)
    return station.pose(target, LIFT * smooth((phase - 2.0) / .6)), 0., "Retreat", None


def populate(viewer):
    box = viewer.add_box
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    box("cell floor", (0, .08, -.027), (2.5, 1.9, .05), (.26, .31, .35, 1))
    box("floor pan", (0, .31, .275), (1.9, .58, .045), BODY)
    box("roof skin", (0, .31, .81), (1.06, .47, .038), BODY)
    box("rear bulkhead", (-.82, .31, .43), (.06, .56, .31), BODY)
    box("front bulkhead", (.82, .31, .43), (.06, .56, .31), BODY)
    for side in (0, .61):
        box("rocker", (0, side, .32), (1.88, .05, .09), BODY)
        box("roof rail", (0, side, .79), (1.17, .05, .055), BODY)
        for x in (-.57, 0, .57):
            box("body pillar", (x, side + (.027 if side == 0 else -.027), .56),
                (.055, .05, .46), BODY)
    for x in (-.68, .68):
        box("fixture post", (x, .3, .12), (.13, .27, .24), STEEL)

    robots = []
    colors = (*FLEET_COLORS, (.69, .42, .77, 1))
    for station, color in zip(STATIONS, colors, strict=True):
        x, y, height = station.x, station.y, station.pedestal
        box("robot base plate", (x, y, .009), (.25, .25, .018), STEEL)
        if height:
            for dx in (-.087, .087):
                for dy in (-.087, .087):
                    box("pedestal leg", (x + dx, y + dy, height / 2), (.036, .036, height), STEEL)
            box("pedestal top", (x, y, height - .012), (.23, .23, .024), STEEL)
        root, joints, _ = build_robot(viewer, geometry=geometry, color=color,
                                      name=f"Robot {station.name}", tool=())
        root.setPos(x, y, height)
        root.setH(90)
        root.setScale(station.scale)
        flange = joints[-1][0]
        nodes = tuple(box(name, center, size, paint, parent=flange)
                      for name, center, size, paint in gun_parts(0))
        box("weld flange", (x, .006, station.seam), (.22, .010, .075), BODY)
        markers = tuple(box("weld point", (x + dx, -.006, station.seam), (.015, .010, .014), COPPER)
                        for dx in WELD_OFFSETS)
        viewer.add_world_text(station.name, (x, y - .29, .035), scale=.052)
        moving_nodes = tuple((node, center[2]) for node, (name, center, _, _) in zip(nodes, GUN, strict=True)
                             if name in MOVING_ELECTRODE)
        robots.append((station, joints, moving_nodes, markers))
    return robots


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--screenshot", type=Path, help="Render a preview to PNG.")
    parser.add_argument("--time", type=float, default=0.0, help="Preview time in seconds.")
    parser.add_argument("--top", action="store_true", help="Start in the top view.")
    args = parser.parse_args()
    from panda3d.core import Filename, PNMImage, loadPrcFileData

    loadPrcFileData("", "win-size 1440 900\naudio-library-name null")
    if args.screenshot:
        loadPrcFileData("", "window-type offscreen")
    viewer = Panda3DViewer(VisualStateBuffer(), title="SOCS | Spot welding cell")
    base = viewer._base
    try:
        robots = populate(viewer)
        def isometric():
            viewer.set_camera((2.05, -2.87, 1.82), (0, .05, .38), 43)

        def top():
            viewer.set_camera((-.001, .05, 4.65), (0, .05, .22), 47)

        viewer.bind_key("i", isometric)
        viewer.bind_key("t", top)
        (top if args.top else isometric)()
        viewer.add_overlay_text("title", "SPOT WELDING | One side, four robots",
                                position=(-1.43, .88), scale=.052)
        viewer.add_overlay_text("phases", "", position=(-1.43, .78), scale=.044)
        viewer.add_overlay_text("views", "T  Top view     I  Isometric view     R  Replay",
                                position=(-1.43, -.91), scale=.040)

        def update(time):
            labels = []
            for station, joints, moving_nodes, markers in robots:
                angles, closure, phase, active = sample(station, time)
                pose_robot(joints, angles)
                for node, rest_z in moving_nodes:
                    node.setZ(rest_z + electrode_travel(closure))
                for index, marker in enumerate(markers):
                    marker.setColorScale(*(2, 2, 1, 1) if phase == "Weld" and index == active
                                         else (1, 1, 1, 1))
                labels.append(f"{station.name} {phase}")
            viewer.set_overlay_text("phases", "     ".join(labels))

        update(args.time)
        if args.screenshot:
            for _ in range(2):
                base.graphicsEngine.renderFrame()
            image = PNMImage()
            path = Filename.fromOsSpecific(str(args.screenshot.resolve()))
            if not base.win.getScreenshot(image) or not image.write(path):
                raise RuntimeError(f"Could not save {args.screenshot}")
        else:
            def animate(task):
                update(task.time + args.time)
                return task.cont

            def replay():
                base.taskMgr.remove("spot-welding")
                base.taskMgr.add(animate, "spot-welding")

            viewer.bind_key("r", replay)
            replay()
            viewer.run()
    finally:
        base.destroy()


if __name__ == "__main__":
    main()
