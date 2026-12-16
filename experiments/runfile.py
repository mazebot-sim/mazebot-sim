"""A traced run saved to a file and read back, so a run from before a change
(a training, a new model) can be replayed next to one from after it, even
once the simulator has changed (experiments/view.py --compare).

The file is gzipped JSON: the run's result, its trace, which maze it was on
and a label saying who drove.
"""
from __future__ import annotations

import gzip
import json
import os

from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import sim, tracks
from mazesim.robot import RobotState

VERSION = 1


def maze_for(where: dict) -> mz.Maze:
    """The maze a run file names: {"maze": name} (mazesim/mazes.py), or as
    older files did, {"track": name} or {"seed", "cols", "rows"}."""
    if "maze" in where:
        from mazesim import mazes
        return mazes.get(where["maze"]).maze
    if "track" in where:
        return tracks.track(where["track"])
    return mz.generate(where["cols"], where["rows"], seed=where["seed"])


def save(path: str, result: sim.RunResult, where: dict, label: str) -> None:
    frames = [[f.t, [f.state.x, f.state.y, f.state.theta, f.state.v_left, f.state.v_right],
               list(vars(f.telemetry).values()), list(vars(f.out).values()), f.route, f.touches]
              for f in result.trace]
    fields = {k: v for k, v in vars(result).items() if k not in ("trace", "touch_points")}
    doc = {"version": VERSION, "label": label, "maze": where, "result": fields,
           "touch_points": result.touch_points, "trace": frames}
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with gzip.open(path, "wt", encoding="utf-8") as f:
        json.dump(doc, f, separators=(",", ":"))


def load(path: str) -> tuple[sim.RunResult, dict, str]:
    """(the result with its trace, where it was run, its label)."""
    with gzip.open(path, "rt", encoding="utf-8") as f:
        doc = json.load(f)
    if doc.get("version") != VERSION:
        raise ValueError(f"{path}: run file version {doc.get('version')}, expected {VERSION}")
    trace = [sim.Frame(t, RobotState(*state), fw.Telemetry(*tel), fw.Outputs(*out), route, touches)
             for t, state, tel, out, route, touches in doc["trace"]]
    result = sim.RunResult(**doc["result"], trace=trace,
                           touch_points=[tuple(p) for p in doc["touch_points"]])
    return result, doc["maze"], doc["label"]
