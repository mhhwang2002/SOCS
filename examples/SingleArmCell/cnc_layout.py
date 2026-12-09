"""Static Panda3D layout for a three-arm CNC tending and inspection cell."""

from argparse import ArgumentParser
from dataclasses import dataclass
from json import loads
from math import atan2, degrees, hypot, remainder, tau
from pathlib import Path

from socs.visual3D.panda_viewer import Panda3DViewer
from socs.visualization.state import VisualStateBuffer

from .abb_inspection import tool_down
from .abb_panda import ASSET, FLEET_COLORS, build_robot, pose_robot
from .abb_space_time import within_limits

STEEL = (.34, .43, .49, 1)
SHELL = (.70, .78, .81, 1)
DARK = (.12, .19, .24, 1)
GREEN = (.18, .59, .41, 1)
RED = (.78, .30, .24, 1)
CYAN = (.16, .57, .66, 1)
LABEL = (.96, .98, 1, 1)


@dataclass(frozen=True)
class Station:
    name: str
    xy: tuple[float, float]
    surface: float


RAW = Station("1  RAW STOCK", (-.70, -.53), .24)
CNC = Station("2  CNC FIXTURE", (0, .045), .28)
BUFFER = Station("3  BUFFER  1 SLOT", (.41, .11), .23)
VISION = Station("4  VISION", (.79, .26), .25)
GOOD = Station("5  PASS", (.84, .55), .24)
REJECT = Station("REJECT", (.59, .72), .24)
ARMS = (
    ("A", "LOAD CNC", (-.39, -.25), (RAW, CNC)),
    ("B", "UNLOAD CNC", (.31, -.29), (CNC, BUFFER)),
    ("C", "INSPECT / SORT", (.48, .47), (BUFFER, VISION, GOOD, REJECT)),
)


def heading(base, station):
    return atan2(station.xy[1] - base[1], station.xy[0] - base[0])


def mount_heading(arm, base):
    facing = heading(base, CNC if arm != "C" else BUFFER)
    return facing + {"A": -.35, "B": 0, "C": .35}[arm]


def work_poses():
    """Return joint-limit-checked vertical tool poses for each approach and grasp."""
    poses = {}
    for arm, _, base, stations in ARMS:
        yaw = mount_heading(arm, base)
        for station in stations:
            angle = remainder(heading(base, station) - yaw, tau)
            reach = hypot(station.xy[0] - base[0], station.xy[1] - base[1])
            pair = tuple(tool_down(angle, reach, station.surface + height) for height in (.08, .028))
            if not all(map(within_limits, pair)):
                raise ValueError(f"ABB {arm} cannot reach {station.name} within its joint limits.")
            poses[arm, station.name] = pair
    return poses


def populate(viewer):
    poses = work_poses()
    box, text = viewer.add_box, viewer.add_world_text
    geometry = loads(ASSET.read_text(encoding="utf-8"))
    box("floor", (.02, .07, -.023), (2.16, 1.91, .04), (.91, .94, .95, 1))
    for i in range(-8, 11):
        x = i / 10
        grid = (.78, .83, .86, 1)
        viewer.add_polyline(((x, -.86, .001), (x, 1, .001)), grid, 1).setLightOff()
        viewer.add_polyline(((-1.05, x, .001), (1.08, x, .001)), grid, 1).setLightOff()

    def tray(station, color, rows=1, columns=1):
        x, y = station.xy
        z = station.surface
        width, depth = max(.14, columns * .064 + .03), max(.13, rows * .064 + .03)
        box(station.name + " pedestal", (x, y, z / 2), (width * .79, depth * .76, z), STEEL)
        box(station.name, (x, y, z - .012), (width, depth, .024), color)
        for row in range(rows):
            for col in range(columns):
                dx, dy = (col - (columns - 1)/2)*.064, (row - (rows - 1)/2)*.064
                box("part pocket", (x+dx, y+dy, z+.001), (.042, .038, .003), DARK)
        text(station.name, (x, y - depth/2 - .027, z+.018), scale=.041, color=LABEL)

    tray(RAW, STEEL, 2, 3)
    tray(BUFFER, CYAN)
    tray(GOOD, GREEN, 2, 2)
    tray(REJECT, RED)
    for dx, dy in ((-.064, -.032), (0, -.032), (.064, -.032), (-.064, .032), (.064, .032)):
        box("raw housing", (RAW.xy[0]+dx, RAW.xy[1]+dy, RAW.surface+.014),
            (.039, .035, .028), (.70, .76, .79, 1))

    # Open machine front faces the loading and unloading robots.
    box("CNC base", (0, .22, .115), (.49, .54, .23), DARK)
    box("CNC back", (0, .46, .38), (.49, .055, .55), SHELL)
    for sign in (-1, 1):
        box("CNC side", (.23*sign, .22, .39), (.045, .49, .43), SHELL)
        box("fixture jaw", (.062*sign, CNC.xy[1], .285), (.022, .065, .01), DARK)
    box("CNC top", (0, .22, .635), (.49, .53, .07), SHELL)
    box("CNC fixture", (*CNC.xy, .255), (.19, .16, .05), STEEL)
    box("spindle", (0, .19, .501), (.075, .078, .15), STEEL)
    box("tool", (0, .19, .405), (.021, .021, .05), DARK)
    box("CNC status", (.117, -.04, .604), (.15, .015, .036), DARK)
    box("ready light", (.156, -.049, .603), (.019, .006, .019), GREEN)
    text(CNC.name, (0, -.06, .675), scale=.064, color=LABEL)

    tray(VISION, STEEL)
    vx, vy = VISION.xy
    box("camera upright", (vx + .065, vy+.055, .356), (.032, .036, .21), DARK)
    box("camera", (vx + .022, vy, .458), (.105, .072, .054), DARK)
    box("sensor face", (vx + .009, vy, .425), (.067, .053, .012), CYAN)

    for (arm, role, location, _), color in zip(ARMS, FLEET_COLORS, strict=True):
        root, joints, _ = build_robot(viewer, geometry=geometry, color=color, name=f"ABB {arm}")
        root.setPos(*location, 0)
        root.setH(degrees(mount_heading(arm, location)))
        preview = {"A": RAW, "B": BUFFER, "C": GOOD}[arm]
        pose_robot(joints, poses[arm, preview.name][0])
        text(f"{arm}  {role}", (location[0], location[1] - .116, .09), scale=.045, color=LABEL)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--screenshot", type=Path, help="Render the layout to PNG.")
    args = parser.parse_args()
    from panda3d.core import Filename, PNMImage, loadPrcFileData

    loadPrcFileData("", "win-size 1440 900\naudio-library-name null")
    if args.screenshot:
        loadPrcFileData("", "window-type offscreen")
    viewer = Panda3DViewer(VisualStateBuffer(), title="SOCS | CNC tending layout")
    base = viewer._base
    base.setBackgroundColor(1, 1, 1, 1)

    def iso():
        viewer.set_camera((2.05, -2.74, 2.36), (0, .04, .18), 39)

    try:
        populate(viewer)
        iso()
        viewer.bind_key("i", iso)
        viewer.bind_key("t", lambda: viewer.set_camera((0, .039, 3.58), (0, .04, 0), 39))
        viewer.add_overlay_text("title", "CNC TENDING CELL | Layout preview",
                                position=(-1.43, .87), scale=.054)
        viewer.add_overlay_text("flow", "Raw stock > CNC > Buffer > Vision > Pass / Reject",
                                position=(-1.43, .77), scale=.045)
        viewer.add_overlay_text("keys", "T  Top view     I  Isometric view",
                                position=(-1.43, -.91), scale=.041)
        if args.screenshot:
            for _ in range(2):
                base.graphicsEngine.renderFrame()
            image = PNMImage()
            path = Filename.fromOsSpecific(str(args.screenshot.resolve()))
            if not base.win.getScreenshot(image) or not image.write(path):
                raise RuntimeError(f"Could not save {args.screenshot}")
        else:
            viewer.run()
    finally:
        base.destroy()


if __name__ == "__main__":
    main()
