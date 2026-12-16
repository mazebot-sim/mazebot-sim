"""Many runs: the same attempts for every comparison, one process per core.
Writes every run to runs/batch_<name>.csv and prints, per run profile, the
share finished, the competition score and the wall touches.

    uv run python -m experiments.batch                       # the test set, all 100
    uv run python -m experiments.batch val --mazes 200       # the first 200 validation mazes
    uv run python -m experiments.batch test --policy runs/ppo/best.zip
    uv run python -m experiments.batch track:demo test:92    # single mazes

The mazes are named as everywhere (mazesim/mazes.py): a set, test or val,
or single mazes, test:N, val:N or track:NAME. Each seed decides its maze,
its size and the robot's uncertain values, so every driver meets the same
attempts. --measured drives the robot as measured instead, --size fixes the
size (e.g. 4x4): the reference's other sets (docs/reference.md).

With --policy a trained model (rl/) drives the corridors, so its table sets
straight against the firmware's own. It needs the rl extra, or the gym
extra for 'constant:SPEED,STEER', a fixed correction to the PID. Add --c to
run it as the robot would: the integer network in C (rl/export.py,
firmware/policy/policy.c).

The test set gives the score; the validation set is only for choosing
(experiments/validate.py, tuning), so the test set never takes part in a
choice.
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
from mazesim import mazes, sim

PROFILES = {"safe": fw.PROFILE_SAFE, "demon": fw.PROFILE_DEMON, "super": fw.PROFILE_SUPER_DEMON}
FIELDS = ["profile", "maze", "maze_seed", "cols", "rows", "outcome", "score", "timed", "search_time",
          "time", "touches_search", "touches_return"]


@dataclass(frozen=True)
class Job:
    profile: str
    maze: str                         # a maze's name (mazesim/mazes.py), e.g. test:6
    policy: str | None = None         # a trained model (.zip) or 'constant:SPEED,STEER'; None: the PID
    c: bool = False                   # the policy as the integer network in C
    measured: bool = False            # the robot as measured, not drawn from the seed
    size: str | None = None           # a fixed size, e.g. 4x4; None: drawn from the seed


_models = {}                          # per worker process: each model is loaded once


def _driver(spec: str, profile: int):
    from rl import env as rl_env  # the gym extra; rl.env imports this module
    if spec not in _models:
        _models[spec] = rl_env.load(spec)
    return rl_env.Driver(_models[spec], profile)


def run_one(job: Job) -> dict:
    """One attempt; its maze's name says everything needed to replay it."""
    a = mazes.get(job.maze, job.measured, job.size)
    profile = PROFILES[job.profile]
    if job.policy and job.c:
        from rl import export
        r = sim.run(a.maze, seed=a.seed, profile=profile, p=a.robot, net=export.weights(job.policy))
    else:
        policy = _driver(job.policy, profile) if job.policy else None
        r = sim.run(a.maze, seed=a.seed, profile=profile, p=a.robot, policy=policy)
    return {"profile": job.profile, "maze": job.maze, "maze_seed": a.seed,
            "cols": a.maze.cols, "rows": a.maze.rows,
            "outcome": r.outcome, "score": r.score, "timed": r.timed, "search_time": r.search_time,
            "time": r.time, "touches_search": r.touches_search, "touches_return": r.touches_return}


def _progress(total: int):
    """A progress line on a terminal (tqdm, the rl extra); None without."""
    try:
        from tqdm import tqdm
    except ImportError:
        return None
    return tqdm(total=total, unit="run", disable=None, dynamic_ncols=True,
                bar_format="{percentage:3.0f}% |{bar:20}| {n}/{total} runs  {remaining} left")


def run_batch(jobs, workers=None) -> list:
    """Every job's row, in the jobs' order, with a progress line on a terminal."""
    jobs = list(jobs)
    fw.Firmware()                     # build the library once, before the workers load it
    bar = _progress(len(jobs))
    rows = []
    with Pool(workers or os.cpu_count()) as pool:
        for row in pool.imap(run_one, jobs, chunksize=1):    # in order, as each one is done
            rows.append(row)
            if bar is not None:
                bar.update()
    if bar is not None:
        bar.close()
    return rows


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


def expand(names, n=None) -> list:
    """Set names (test, val) as their mazes, the first n of each; single mazes as given."""
    out = []
    for name in names:
        out += mazes.names(name, n) if name in mazes.SETS else [name]
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("mazes", nargs="*", default=["test"],
                    help="sets (test, val) or single mazes (test:N, val:N, track:NAME); default test")
    ap.add_argument("--mazes", dest="n", type=int, default=None, help="the first N of each set")
    ap.add_argument("--profiles", default="safe,demon,super", help="comma-separated: safe, demon, super")
    ap.add_argument("--measured", action="store_true", help="the robot as measured, not drawn per seed")
    ap.add_argument("--size", help="every maze this size, e.g. 4x4, not drawn per seed")
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--name", default=None, help="output: runs/batch_<name>.csv")
    ap.add_argument("--policy", default=None,
                    help="a trained model (.zip) or 'constant:SPEED,STEER' drives the corridors")
    ap.add_argument("--c", action="store_true",
                    help="run the policy as the integer network in C, as the robot would")
    args = ap.parse_args(argv)
    profiles = args.profiles.split(",")
    if args.policy and "super" in profiles:
        if args.profiles != ap.get_default("profiles"):
            ap.error("a policy drives safe and demon only (rl/env.py)")
        profiles = ["safe", "demon"]
    if args.c and not args.policy:
        ap.error("--c needs --policy")
    names = expand(args.mazes, args.n)
    for name in names:
        try:
            mazes.get(name, size=args.size)      # a bad name fails here, not in the workers
        except (ValueError, KeyError) as e:
            ap.error(str(e))
    jobs = [Job(p, m, args.policy, args.c, args.measured, args.size) for p in profiles for m in names]
    start = time.time()
    rows = run_batch(jobs, args.workers)
    path = os.path.join("runs", f"batch_{args.name or time.strftime('%Y%m%d_%H%M%S')}.csv")
    save(rows, path)
    print(table(rows, profiles))
    print(f"\n{len(rows)} runs in {time.time() - start:.0f} s, written to {path}")


if __name__ == "__main__":
    main()
