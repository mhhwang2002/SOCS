"""Export the two validated SVH plans as self-contained WebGL replays."""

from json import loads
from pathlib import Path

from .WeldBrowserReplay import write_tracks
from .WeldPointPlanner import EDGES, WeldPointPlanner


def export(name):
    source = Path(__file__).with_name(f"weld_svh_{name}.json")
    plan = loads(source.read_text(encoding="utf8"))
    tracks = plan["tracks_q_rad_closure"]
    arms = [WeldPointPlanner(e) for e in EDGES if e.name in tracks]
    events = {r: [(job["start_tick"], job["end_tick"], job["label"])
                  for job in plan["schedule"] if job["robot"] == r] for r in tracks}
    completed = {r: len(track)-1 for r, track in tracks.items()}
    return write_tracks(source.with_suffix(".html"), arms, tracks, events, completed, "svh")


if __name__ == "__main__":
    for name in ("AD", "ABCD"):
        print(export(name))
