"""A trained policy against the firmware on every evaluation set, in one go.

    uv run python -m experiments.evaluate runs/ppo/model.zip

Runs the firmware, the policy (the Python model) and the policy as the
integer network in C (as Styrmodul would run it) on the test set (mazesim/mazes.py,
test:1 to test:100) four ways: each maze 4 x 4 or its own size, the robot
as measured or drawn per seed; safe and demon. Prints a table and writes it,
with every run, next to the model: evaluation.md and evaluation.csv.

Finished is the share of attempts that finish. Score is the mean
competition score over finished attempts, as in docs/reference.md; "Paired"
is the mean over the mazes both the firmware and the policy finished, so a
driver that finishes more, harder mazes is not counted slower for it.
"""
from __future__ import annotations

import argparse
import csv
import os
import statistics
import time

from experiments import batch
from mazesim import mazes

SETS = [                                   # name, fixed size, the robot as measured
    ("4x4", "4x4", True),
    ("mixed", None, True),
    ("4x4, values drawn", "4x4", False),
    ("mixed, values drawn", None, False),
]
DRIVERS = ["firmware", "policy", "policy (C)"]
PROFILES = ["safe", "demon"]


def jobs(model: str, n: int | None = None):
    """(set, driver, Job) for every run, on the first n test mazes (all: None)."""
    out = []
    for name, size, measured in SETS:
        for driver in DRIVERS:
            policy = None if driver == "firmware" else model
            for profile in PROFILES:
                for maze in mazes.names("test", n):
                    out.append((name, driver, batch.Job(profile, maze, policy, driver == "policy (C)",
                                                        measured, size)))
    return out


def _cell(rows) -> str:
    s = batch.summarise(rows)
    score = f"{s.mean_score:.2f} s" if s.mean_score is not None else "-"
    return f"{s.finished_share:.0%}, {score}"


def _paired(firmware, policy) -> str:
    fw_by = {r["maze_seed"]: r for r in firmware if r["outcome"] == batch.sim.FINISHED}
    both = [(fw_by[r["maze_seed"]]["score"], r["score"]) for r in policy
            if r["outcome"] == batch.sim.FINISHED and r["maze_seed"] in fw_by]
    if not both:
        return "-"
    a, b = statistics.mean(x for x, _ in both), statistics.mean(y for _, y in both)
    return f"{a:.2f} -> {b:.2f} s ({len(both)})"


def table(results) -> str:
    """results: (set, driver, row) for every run."""
    lines = ["| Set | Profile | Firmware | Policy | Policy (C) | Paired, firmware -> policy (mazes) |",
             "|---|---|---|---|---|---|"]
    for name, _, _ in SETS:
        for profile in PROFILES:
            by = {d: [r for s, dd, r in results if s == name and dd == d and r["profile"] == profile]
                  for d in DRIVERS}
            lines.append(f"| {name} | {profile} | " + " | ".join(_cell(by[d]) for d in DRIVERS)
                         + f" | {_paired(by['firmware'], by['policy'])} |")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("model", help="a trained model (.zip)")
    ap.add_argument("--mazes", type=int, default=None, help="the first N test mazes (default all)")
    ap.add_argument("--workers", type=int, default=None)
    args = ap.parse_args(argv)

    start = time.time()
    planned = jobs(args.model, args.mazes)
    rows = batch.run_batch([j for _, _, j in planned], args.workers)
    results = [(s, d, r) for (s, d, _), r in zip(planned, rows, strict=True)]
    text = table(results)
    out = os.path.dirname(os.path.abspath(args.model))
    with open(os.path.join(out, "evaluation.md"), "w") as f:
        f.write(f"Evaluation of {os.path.basename(args.model)}, {time.strftime('%Y-%m-%d')}, "
                f"test:1 to test:{len(mazes.seeds('test', args.mazes))} per set (experiments/evaluate.py)\n\n{text}\n")
    with open(os.path.join(out, "evaluation.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["set", "driver", *batch.FIELDS])
        w.writeheader()
        for s, d, r in results:
            w.writerow({"set": s, "driver": d, **r})
    print(text)
    print(f"\n{len(rows)} runs in {time.time() - start:.0f} s, written to {out}/evaluation.md and .csv")


if __name__ == "__main__":
    main()
