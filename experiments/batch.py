"""Many runs: the same mazes and seeds for every comparison, one process per
core. Writes every run to runs/batch_<name>.csv and prints, per run profile,
the share finished, the competition score and the wall touches.

    uv run python -m experiments.batch                     # the reference set
    uv run python -m experiments.batch --mazes 20 --profiles demon
    uv run python -m experiments.batch --policy runs/ppo/model.zip --profiles safe,demon
    uv run python -m experiments.batch --sizes 4x4-7x9     # the mixed-size set
    uv run python -m experiments.batch --randomise         # the robot's values drawn too

With --policy a trained model (rl/) drives the corridors, on the same mazes
and seeds, so its table sets straight against the firmware's own
(docs/reference.md). It needs the rl extra, or the gym extra for
'constant:SPEED,STEER', a fixed correction to the PID. Add --c to run it as the robot would: the integer
network in C (rl/export.py, firmware/policy/policy.c).

Maze seeds 1..N are the evaluation (test) set: the reference score and every
comparison use them. Seeds 1000..1399 are the validation set, only for
choosing among a run's checkpoints (experiments/validate.py), so the test
set never takes part in a choice. They are 4 x 4, or with --sizes each seed draws its
own size in the range from the seed alone (size_for()), so the mixed-size
set is the same for everyone too. With --randomise each seed also draws the
robot's uncertain values (mazesim/params.py RANDOMISED) from the seed alone
(robot_for()): how well a driver copes when the robot is not quite the
model. Training (milestone 4) draws its mazes from
TRAIN_SEED_START upwards, so a policy is always evaluated on mazes it has
not seen.
"""
from __future__ import annotations

import argparse
import csv
import os
import random
import statistics
import time
from collections import Counter
from dataclasses import dataclass
from multiprocessing import Pool

from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import sim
from mazesim.params import G05, RobotParams, randomised

PROFILES = {"safe": fw.PROFILE_SAFE, "demon": fw.PROFILE_DEMON, "super": fw.PROFILE_SUPER_DEMON}
REFERENCE_MAZES = 100                 # evaluation (test) set: maze seeds 1..100
VALIDATION_SEED_START = 1_000         # validation set: 1000 up (validate.py), to choose a checkpoint
VALIDATION_MAZES = 100
TRAIN_SEED_START = 100_000            # training mazes, never evaluated on
COLS, ROWS = 4, 4
MIXED_SIZES = "4x4-7x9"               # training and the mixed-size set: up to the largest buildable maze
FIELDS = ["profile", "maze_seed", "cols", "rows", "outcome", "score", "timed", "search_time",
          "time", "touches_search", "touches_return"]


def parse_sizes(text: str) -> tuple[int, int, int, int]:
    """'4x4-7x9' -> (4, 4, 7, 9): the smallest and largest cols x rows."""
    small, large = text.split("-")
    (c0, r0), (c1, r1) = ((int(v) for v in part.split("x")) for part in (small, large))
    if not (2 <= c0 <= c1 and 2 <= r0 <= r1):
        raise ValueError(f"sizes {text!r}: give smallest-largest, e.g. 4x4-7x9")
    return c0, r0, c1, r1


def draw_size(rng, sizes) -> tuple[int, int]:
    """cols and rows drawn evenly in the range; rng has randint() (random.Random)
    or integers() (numpy's Generator)."""
    c0, r0, c1, r1 = sizes
    if hasattr(rng, "integers"):
        return int(rng.integers(c0, c1 + 1)), int(rng.integers(r0, r1 + 1))
    return rng.randint(c0, c1), rng.randint(r0, r1)


def robot_for(maze_seed: int) -> RobotParams:
    """An evaluation run's robot with its uncertain values drawn, from the
    seed alone: the same for every driver."""
    return randomised(random.Random(f"robot {maze_seed}"))


def size_for(maze_seed: int, sizes) -> tuple[int, int]:
    """An evaluation maze's size, from its seed alone."""
    return draw_size(random.Random(f"size {maze_seed}"), sizes)


@dataclass(frozen=True)
class Job:
    profile: str
    maze_seed: int
    cols: int = COLS
    rows: int = ROWS
    policy: str | None = None         # a trained model (.zip) or 'constant:SPEED,STEER'; None: the PID
    c: bool = False                   # the policy as the integer network in C
    randomise: bool = False           # the robot's uncertain values drawn from the seed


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
    p = robot_for(job.maze_seed) if job.randomise else G05
    if job.policy and job.c:
        from rl import export
        r = sim.run(maze, seed=job.maze_seed, profile=profile, p=p, net=export.weights(job.policy))
    else:
        policy = _driver(job.policy, profile) if job.policy else None
        r = sim.run(maze, seed=job.maze_seed, profile=profile, p=p, policy=policy)
    return {"profile": job.profile, "maze_seed": job.maze_seed, "cols": job.cols, "rows": job.rows,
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


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mazes", type=int, default=REFERENCE_MAZES, help="maze seeds 1..N")
    ap.add_argument("--profiles", default="safe,demon,super", help="comma-separated: safe, demon, super")
    ap.add_argument("--cols", type=int, default=COLS)
    ap.add_argument("--rows", type=int, default=ROWS)
    ap.add_argument("--sizes", help=f"each maze its own size in a range, e.g. {MIXED_SIZES}; "
                    "in place of --cols and --rows")
    ap.add_argument("--randomise", action="store_true",
                    help="each seed also draws the robot's uncertain values (robot_for())")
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
    sizes = parse_sizes(args.sizes) if args.sizes else None
    jobs = [Job(p, s, *(size_for(s, sizes) if sizes else (args.cols, args.rows)), args.policy, args.c,
                args.randomise)
            for p in profiles for s in range(1, args.mazes + 1)]
    start = time.time()
    rows = run_batch(jobs, args.workers)
    path = os.path.join("runs", f"batch_{args.name or time.strftime('%Y%m%d_%H%M%S')}.csv")
    save(rows, path)
    print(table(rows, profiles))
    print(f"\n{len(rows)} runs in {time.time() - start:.0f} s, written to {path}")


if __name__ == "__main__":
    main()
