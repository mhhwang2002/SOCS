"""Export a self-contained WebGL replay from executed weld commands."""

from json import dumps, loads
from pathlib import Path
from tempfile import mkdtemp
from webbrowser import open as open_browser

from socs.spatial import OBB

from .WeldPointPlanner import FRAME_INTERVAL
from .door_weld import ASSET, AXES, pose_boxes, scaled, transform


METHOD_NAMES = {"svh": "CUDA SVH | DEVS weld plan",
                "sweeping": "CoupledSweepingRRT", "timed": "CoupledTimedRRT",
                "before": "Before | No traffic control", "fifo": "FIFO traffic control"}


def matrix(axes, origin):
    return tuple(round(value, 7) for axis in (*axes, origin) for value in (*axis, 0.))[:-1] + (1.,)


def box_matrix(box):
    return matrix(tuple(scaled(axis, 2 * half) for axis, half in zip(box.axes, box.half_sizes, strict=True)), box.center)


def write_replay(path, arms, tracks, traffic, method, *, highlights=()):
    events = {name: [(item.start, item.start + item.command.duration, item.command.label)
                     for item in traffic.executed if item.command.robot == name] for name in tracks}
    return write_tracks(path, arms, tracks, events, traffic.completed, method, highlights=highlights)


def write_tracks(path, arms, tracks, events, completed, method, *, highlights=()):
    model = loads(ASSET.read_text(encoding="utf-8"))
    scenes = []
    for arm in arms:
        frames = []
        for q, closure in tracks[arm.edge.name]:
            boxes = pose_boxes(arm.edge, q, closure, arm.joints, arm.links)
            links = [matrix(tuple(scaled(axis, arm.edge.scale) for axis in box.axes),
                            transform(box.center, box.axes, scaled(center, -1)))
                     for (_, center, _), (_, box) in zip(arm.links, boxes)]
            frames.append([*links, *(box_matrix(box) for _, box in boxes[len(links):])])
        scenes.append(frames)
    markers = [[box_matrix(OBB((x, -.006, z), AXES, (.005, .002, .005)))
                for x, z in arm.edge.welds] for arm in arms]
    content = dict(title=METHOD_NAMES[method], interval=FRAME_INTERVAL, meshes=model["meshes"], markers=markers,
                   fixtures=[(name, box_matrix(box)) for name, box in arms[0].obstacles],
                   scenes=scenes, events=events, completed=completed, highlights=sorted(highlights))
    template = Path(__file__).with_name("weld_browser_replay.html").read_text(encoding="utf-8")
    path.write_text(template.replace("/* REPLAY_DATA */", dumps(content, separators=(",", ":"))), encoding="utf-8")
    return path


def animate_browser(arms, tracks, traffic, method, *, highlights=()):
    path = Path(mkdtemp(prefix="socs-weld-")) / f"{method}.html"
    write_replay(path, arms, tracks, traffic, method, highlights=highlights)
    print(f"Browser replay: {path}", flush=True)
    open_browser(path.as_uri())
