"""Run the comparison track (mazesim/tracks.py, `test`) and save the runs, so
the robot's driving before a training can be set beside its driving after.

    uv run python -m experiments.test_track                          # the firmware: "before"
    uv run python -m experiments.test_track --policy runs/ppo1/model.zip
    uv run python -m experiments.view --track test --start lift \\
        --compare runs/test_track/firmware-safe.json.gz runs/test_track/ppo1-safe.json.gz

Writes runs/test_track/<label>-<profile>.json.gz for each run profile and
prints its score. The label is "firmware", or the model's folder (runs/ppo1/
model.zip -> ppo1), or --label. The same model on the same track gives the
same run every time; a saved run keeps it after the simulator changes.
rl/train.py runs the track at every checkpoint too (test_track.csv).
"""
from __future__ import annotations

import argparse
import os

from experiments import runfile
from experiments.batch import PROFILES
from mazesim import sim, tracks

TRACK = "test"
SEED = 1                      # the run's seed: sensor noise, the boards' clock offsets
OUT = os.path.join("runs", "test_track")
FIELDS = ["outcome", "score", "timed", "search_time", "touches_search", "touches_return"]


def label_for(spec: str | None) -> str:
    if not spec or spec == "firmware":
        return "firmware"
    if spec.startswith("constant:"):
        return spec.replace(":", "-").replace(",", "_")
    name = os.path.splitext(os.path.basename(spec))[0]
    return os.path.basename(os.path.dirname(os.path.abspath(spec))) if name == "model" else name


def run(profile: str, policy=None, trace: bool = True) -> sim.RunResult:
    """One run on the track. policy: None for the firmware alone, or what
    sim.run() takes (rl.env.Driver)."""
    return sim.run(tracks.track(TRACK), seed=SEED, profile=PROFILES[profile], trace=trace,
                   policy=policy)


def row(result: sim.RunResult) -> dict:
    return {k: getattr(result, k) for k in FIELDS}


def line(label: str, profile: str, result: sim.RunResult) -> str:
    if result.score is not None:
        return (f"{label:>16} {profile:5}  {result.outcome:8}  score {result.score:6.2f} s "
                f"(way back {result.timed:5.2f} s, touches {result.touches_search} + "
                f"{result.touches_return})")
    return (f"{label:>16} {profile:5}  {result.outcome:8}  after {result.time:5.1f} s "
            f"(touches {result.touches_search} + {result.touches_return})")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--policy", help="a trained model (.zip) or 'constant:SPEED,STEER'; "
                    "default: the firmware alone")
    ap.add_argument("--profiles", default="safe,demon", help="comma-separated run profiles")
    ap.add_argument("--label", help="the name in the file name; default from --policy")
    ap.add_argument("--out", default=OUT, help="folder for the run files")
    args = ap.parse_args(argv)

    label = args.label or label_for(args.policy)
    model = None
    if args.policy:
        from rl import env as rl_env  # the gym extra
        model = rl_env.load(args.policy)
    for profile in args.profiles.split(","):
        policy = rl_env.Driver(model, PROFILES[profile]) if model is not None else None
        result = run(profile, policy)
        path = os.path.join(args.out, f"{label}-{profile}.json.gz")
        runfile.save(path, result, {"track": TRACK}, label)
        print(f"{line(label, profile, result)}  -> {path}")


if __name__ == "__main__":
    main()
