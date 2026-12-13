"""Choose a training run's best checkpoint on the validation mazes.

    uv run python -m experiments.validate runs/ppo-final

Scores every saved policy of the run (checkpoints/ and model.zip), and the
firmware for comparison, on the validation set: maze seeds from 1000 up,
apart from both the training mazes and the evaluation (test) mazes 1..100.
Each seed draws its own size (4x4-7x9) and the robot's uncertain values,
as in training; safe and demon, the Python model.

Two rounds. Every policy runs the first --mazes seeds (1000..1099). Neighbouring
checkpoints differ by a few attempts in a hundred, about what chance moves
on 100 mazes, so the --finalists best by each rank then run --confirm more
seeds (1100..1399), and the choice is made among them on all of their
seeds.

Three choices, each with its C network: best.zip (safe and demon
together), best_safe.zip and best_demon.zip (each profile on its own: the
checkpoint that drives safe best is often not the one that drives demon
best, and the robot chooses its profile at Start). Only these are then
scored on the test mazes (experiments/evaluate.py): choosing among
checkpoints by the test mazes would make their result look better than it
is on mazes the policy has never seen.

Rank: the mean score per attempt, a failed attempt counted as FAIL_SCORE
seconds (lower is better), so finishing and speed both count. Every run is
kept in validation_runs.csv, so a policy is never run twice on a seed;
validation.csv (one row per policy) and validation.md are written anew.
"""
from __future__ import annotations

import argparse
import csv
import glob
import os
import re
import shutil
import statistics
import time

from experiments import batch

FAIL_SCORE = 120.0          # s: twice a slow finished attempt on the largest mazes (~60 s)
PROFILES = ["safe", "demon"]
CHOICES = [("best", PROFILES), ("best_safe", ["safe"]), ("best_demon", ["demon"])]
FINALISTS = 5               # per choice, to the second round
CONFIRM_MAZES = 300         # more seeds per profile for the finalists
FIELDS = ["policy", "steps", "mazes", "rank_score", "rank_safe", "rank_demon", "finished",
          "mean_score", "touches_per_run"]
RUN_FIELDS = ["policy", "profile", "maze_seed", "outcome", "score", "touches_search", "touches_return"]


def seeds(n: int = batch.VALIDATION_MAZES) -> range:
    return range(batch.VALIDATION_SEED_START, batch.VALIDATION_SEED_START + n)


def jobs(policy: str | None, n: int = batch.VALIDATION_MAZES, skip=frozenset()) -> list:
    """Every (profile, seed) of the first n validation seeds, but those in skip."""
    sizes = batch.parse_sizes(batch.MIXED_SIZES)
    return [batch.Job(profile, s, *batch.size_for(s, sizes), policy, False, True)
            for profile in PROFILES for s in seeds(n) if (profile, s) not in skip]


def rank_score(rows) -> float:
    return statistics.mean(r["score"] if r["outcome"] == batch.sim.FINISHED else FAIL_SCORE for r in rows)


def summary(name: str, steps: int, rows) -> dict:
    s = batch.summarise(rows)
    out = {"policy": name, "steps": steps, "mazes": len(rows) // len(PROFILES),
           "rank_score": round(rank_score(rows), 3)}
    for profile in PROFILES:
        out[f"rank_{profile}"] = round(rank_score([r for r in rows if r["profile"] == profile]), 3)
    out.update({"finished": round(s.finished_share, 3),
                "mean_score": round(s.mean_score, 3) if s.mean_score is not None else "",
                "touches_per_run": round(s.touches_per_run, 3)})
    return out


def finalists(results: list[dict], n: int = FINALISTS) -> list[str]:
    """The n best policies by each choice's rank, without the firmware."""
    chosen = []
    for _, profiles in CHOICES:
        key = rank_key(profiles)
        for r in sorted(results, key=lambda r: float(r[key]))[:n]:
            if r["policy"] not in chosen:
                chosen.append(r["policy"])
    return chosen


def rank_key(profiles) -> str:
    return "rank_score" if len(profiles) > 1 else f"rank_{profiles[0]}"


def policies(run: str) -> list[tuple[str, int]]:
    """(path, steps) of every saved policy in a run, oldest first."""
    found = []
    for path in glob.glob(os.path.join(run, "checkpoints", "model_*_steps.zip")):
        m = re.search(r"model_(\d+)_steps\.zip$", path)
        if m:
            found.append((path, int(m.group(1))))
    final = os.path.join(run, "model.zip")
    if os.path.exists(final):
        from stable_baselines3 import PPO
        found.append((final, PPO.load(final, device="cpu").num_timesteps))
    return sorted(found, key=lambda f: (f[1], f[0]))


def read_runs(path: str) -> dict:
    """{policy: {(profile, seed): row}} from validation_runs.csv."""
    runs = {}
    if os.path.exists(path):
        with open(path) as f:
            for r in csv.DictReader(f):
                row = {"profile": r["profile"], "maze_seed": int(r["maze_seed"]), "outcome": r["outcome"],
                       "score": float(r["score"]) if r["score"] else None,
                       "touches_search": int(r["touches_search"]), "touches_return": int(r["touches_return"])}
                runs.setdefault(r["policy"], {})[(row["profile"], row["maze_seed"])] = row
    return runs


def write_runs(path: str, runs: dict):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=RUN_FIELDS, extrasaction="ignore")
        w.writeheader()
        for name, rows in runs.items():
            for key in sorted(rows):
                w.writerow({"policy": name, **rows[key]})


def score(todo, n: int, runs: dict, workers=None):
    """Runs every (name, path) of todo on the first n seeds it has not run yet, into runs."""
    planned = []
    for name, path in todo:
        done = runs.get(name, {})
        planned += [(name, job) for job in jobs(path, n, skip=done.keys())]
    if not planned:
        return
    rows = batch.run_batch([j for _, j in planned], workers)
    for (name, _), r in zip(planned, rows, strict=True):
        runs.setdefault(name, {})[(r["profile"], r["maze_seed"])] = r


def table(results: list[dict]) -> str:
    lines = [("| Policy | Steps | Mazes | Rank score (s) | Safe | Demon | Finished | "
              "Mean score, finished (s) | Touches per run |"),
             "|---|---|---|---|---|---|---|---|---|"]
    for r in results:
        mean = f"{float(r['mean_score']):.2f}" if r["mean_score"] not in ("", None) else "-"
        lines.append(f"| {r['policy']} | {r['steps']} | {r['mazes']} | {float(r['rank_score']):.2f} | "
                     f"{float(r['rank_safe']):.2f} | {float(r['rank_demon']):.2f} | "
                     f"{float(r['finished']):.0%} | {mean} | {float(r['touches_per_run']):.2f} |")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", help="a training run's folder, e.g. runs/ppo-final")
    ap.add_argument("--mazes", type=int, default=batch.VALIDATION_MAZES,
                    help="validation mazes per profile, every policy")
    ap.add_argument("--finalists", type=int, default=FINALISTS, help="best per choice to the second round")
    ap.add_argument("--confirm", type=int, default=CONFIRM_MAZES,
                    help="more validation mazes per profile for the finalists (0: one round)")
    ap.add_argument("--workers", type=int, default=None)
    args = ap.parse_args(argv)

    start = time.time()
    runs_path = os.path.join(args.run, "validation_runs.csv")
    runs = read_runs(runs_path)
    found = policies(args.run)
    if not found:
        raise SystemExit(f"no saved policy in {args.run}")
    paths = {"firmware": None} | {os.path.relpath(p, args.run): p for p, _ in found}
    steps = {"firmware": 0} | {os.path.relpath(p, args.run): s for p, s in found}
    first = seeds(args.mazes)

    def results(names, n):
        return [summary(name, steps[name],
                        [r for k, r in runs[name].items() if k[1] in range(first.start, first.start + n)])
                for name in names]

    score(list(paths.items()), args.mazes, runs, args.workers)
    write_runs(runs_path, runs)
    final = finalists(results(list(paths)[1:], args.mazes), args.finalists)
    total = args.mazes + args.confirm
    if args.confirm > 0:
        print(f"second round, {args.confirm} more mazes: {', '.join(final)}")
        score([("firmware", None)] + [(name, paths[name]) for name in final], total, runs, args.workers)
        write_runs(runs_path, runs)

    long = {r["policy"]: r for r in results(["firmware", *final], total)}
    short = results(list(paths), args.mazes)
    shown = [long.get(r["policy"], r) for r in short]
    with open(os.path.join(args.run, "validation.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(shown)

    from rl import env as rl_env
    from rl import export
    chosen = []
    for out, profiles in CHOICES:
        key = rank_key(profiles)
        best = min((long[name] for name in final), key=lambda r: float(r[key]))
        shutil.copy(os.path.join(args.run, best["policy"]), os.path.join(args.run, f"{out}.zip"))
        export.write(rl_env.load(os.path.join(args.run, f"{out}.zip")),
                     os.path.join(args.run, f"{out}_policy_net.c"), source=best["policy"])
        fw = float(long["firmware"][key])
        chosen.append(f"{out}.zip: {best['policy']}, {float(best[key]):.2f} s (firmware {fw:.2f} s)")

    text = table(shown)
    rounds = (f"maze seeds {first.start}-{first.start + args.mazes - 1}; the finalists and the firmware "
              f"also {first.start + args.mazes}-{first.start + total - 1}") if args.confirm > 0 else \
             f"maze seeds {first.start}-{first.start + args.mazes - 1}"
    with open(os.path.join(args.run, "validation.md"), "w") as f:
        f.write(f"Validation of {args.run}, {time.strftime('%Y-%m-%d')}: {rounds}, mixed sizes, the "
                f"robot's values drawn, safe and demon (experiments/validate.py). Rank: mean score per "
                f"attempt, a failed attempt counts {FAIL_SCORE:.0f} s.\n\n{text}\n\n"
                + "\n".join(f"- {c}" for c in chosen) + "\n")
    print(f"\n{text}\n\n" + "\n".join(chosen))
    print(f"{time.time() - start:.0f} s; next: python -m experiments.evaluate {args.run}/best.zip "
          f"(and best_safe.zip, best_demon.zip)")


if __name__ == "__main__":
    main()
