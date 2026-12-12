"""Many runs: the same mazes and seeds for every comparison, one process per
core. Writes every run to runs/batch_<name>.csv and prints, per run profile,
the share finished, the competition score and the wall touches.

    uv run python -m experiments.batch                     # the reference set
    uv run python -m experiments.batch --mazes 20 --profiles demon
    uv run python -m experiments.batch --policy runs/ppo/model.zip --profiles safe,demon

With --policy a trained model (rl/) drives the corridors, on the same mazes
and seeds, so its table sets straight against the firmware's own
(docs/reference.md). It needs the rl extra, or the gym extra for
'constant:SPEED,STEER'. Add --c to run it as the robot would: the integer
network in C (rl/export.py, firmware/policy/policy.c).

Maze seeds 1..N are the evaluation set: the reference score and every
comparison use them. Training (milestone 4) draws its mazes from
TRAIN_SEED_START upwards, so a policy is always evaluated on mazes it has
not seen.
"""
from __future__ import annotations

import argparse
import csv
import os
import statistics
import time
from collections import Counter
from dataclasses import dataclass
from multiprocessing import Pool

from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import sim

PROFILES = {"safe": fw.PROFILE_SAFE, "demon": fw.PROFILE_DEMON, "super": fw.PROFILE_SUPER_DEMON}
REFERENCE_MAZES = 100                 # evaluation set: maze seeds 1..100
TRAIN_SEED_START = 100_000            # training mazes, never evaluated on
COLS, ROWS = 4, 4
FIELDS = ["profile", "maze_seed", "cols", "rows", "outcome", "score", "timed", "search_time",
          "time", "touches_search", "touches_return"]


@dataclass(frozen=True)
class Job:
    profile: str
    maze_seed: int
    cols: int = COLS
    rows: int = ROWS
    policy: str | None = None         # a trained model (.zip) or 'constant:SPEED,STEER'; None: the PID
    c: bool = False                   # the policy as the integer network in C


_models = {}                          # per worker process: each model is loaded once


def _driver(spec: str, profile: int):
    from rl import env as rl_env  # the gym extra; rl.env imports this module
    if spec not in _models:
        _models[spec] = rl_env.load(spec)
    return rl_env.Driver(_models[spec], profile)


def run_one(job: Job) -> dict:
    """One attempt; the run's seed is the maze's, so a row can be replayed."""
    maze = mz.generate(job.cols, job.rows, seed=job.maze_seed)
    profile = PROFILES[job.profile]
    if job.policy and job.c:
        from rl import export
        r = sim.run(maze, seed=job.maze_seed, profile=profile, net=export.weights(job.policy))
    else:
        policy = _driver(job.policy, profile) if job.policy else None
        r = sim.run(maze, seed=job.maze_seed, profile=profile, policy=policy)
    return {"profile": job.profile, "maze_seed": job.maze_seed, "cols": job.cols, "rows": job.rows,
            "outcome": r.outcome, "score": r.score, "timed": r.timed, "search_time": r.search_time,
            "time": r.time, "touches_search": r.touches_search, "touches_return": r.touches_return}


def run_batch(jobs, workers=None) -> list:
    fw.Firmware()                     # build the library once, before the workers load it
    with Pool(workers or os.cpu_count()) as pool:
        return pool.map(run_one, jobs, chunksize=1)


@dataclass(frozen=True)
class Summary:
    runs: int
    finished: int
    mean_score: float | None          # over finished runs
    median_score: float | None
    touches_per_run: float
    outcomes: dict

    @property
    def finished_share(self):
        return self.finished / self.runs if self.runs else 0.0


def summarise(rows) -> Summary:
    scores = [r["score"] for r in rows if r["outcome"] == sim.FINISHED]
    return Summary(
        runs=len(rows),
        finished=len(scores),
        mean_score=statistics.mean(scores) if scores else None,
        median_score=statistics.median(scores) if scores else None,
        touches_per_run=sum(r["touches_search"] + r["touches_return"] for r in rows) / max(1, len(rows)),
        outcomes=dict(Counter(r["outcome"] for r in rows)),
    )


def save(rows, path):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)


def table(rows, profiles) -> str:
    lines = ["| Profile | Finished | Mean score (s) | Median (s) | Touches per run | Not finished |",
             "|---|---|---|---|---|---|"]
    for name in profiles:
        s = summarise([r for r in rows if r["profile"] == name])
        fmt = lambda v: f"{v:.2f}" if v is not None else "-"
        others = ", ".join(f"{k} {v}" for k, v in sorted(s.outcomes.items()) if k != sim.FINISHED)
        lines.append(f"| {name} | {s.finished}/{s.runs} ({s.finished_share:.0%}) | {fmt(s.mean_score)} "
                     f"| {fmt(s.median_score)} | {s.touches_per_run:.2f} | {others or '-'} |")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mazes", type=int, default=REFERENCE_MAZES, help="maze seeds 1..N")
    ap.add_argument("--profiles", default="safe,demon,super", help="comma-separated: safe, demon, super")
    ap.add_argument("--cols", type=int, default=COLS)
    ap.add_argument("--rows", type=int, default=ROWS)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--name", default=None, help="output: runs/batch_<name>.csv")
    ap.add_argument("--policy", default=None,
                    help="a trained model (.zip) or 'constant:SPEED,STEER' drives the corridors")
    ap.add_argument("--c", action="store_true",
                    help="run the policy as the integer network in C, as the robot would")
    args = ap.parse_args(argv)
    profiles = args.profiles.split(",")
    if args.policy and "super" in profiles:
        ap.error("a policy drives safe and demon only (rl/env.py)")
    if args.c and not args.policy:
        ap.error("--c needs --policy")
    jobs = [Job(p, s, args.cols, args.rows, args.policy, args.c)
            for p in profiles for s in range(1, args.mazes + 1)]
    start = time.time()
    rows = run_batch(jobs, args.workers)
    path = os.path.join("runs", f"batch_{args.name or time.strftime('%Y%m%d_%H%M%S')}.csv")
    save(rows, path)
    print(table(rows, profiles))
    print(f"\n{len(rows)} runs in {time.time() - start:.0f} s, written to {path}")


if __name__ == "__main__":
    main()
