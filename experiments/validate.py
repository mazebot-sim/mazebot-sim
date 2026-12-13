"""Choose a training run's best checkpoint on the validation mazes.

    uv run python -m experiments.validate runs/ppo-final

Scores every saved policy of the run (checkpoints/ and model.zip), and the
firmware for comparison, on the validation set: maze seeds 1000..1099,
apart from both the training mazes and the evaluation (test) mazes 1..100.
Each seed draws its own size (4x4-7x9) and the robot's uncertain values,
as in training; safe and demon, the Python model.

The best checkpoint is copied to best.zip, with its C network as
best_policy_net.c. Only that one is then scored on the test mazes
(experiments/evaluate.py): choosing among checkpoints by the test mazes
would make their result look better than it is on mazes the policy has
never seen.

Rank: the mean score per attempt, a failed attempt counted as FAIL_SCORE
seconds (lower is better), so finishing and speed both count. Results go to
validation.csv (one row per policy, kept between calls, so a policy is
scored once) and validation.md.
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
FIELDS = ["policy", "steps", "rank_score", "finished", "mean_score", "touches_per_run"]


def seeds(n: int = batch.VALIDATION_MAZES) -> range:
    return range(batch.VALIDATION_SEED_START, batch.VALIDATION_SEED_START + n)


def jobs(policy: str | None, n: int = batch.VALIDATION_MAZES) -> list:
    sizes = batch.parse_sizes(batch.MIXED_SIZES)
    return [batch.Job(profile, s, *batch.size_for(s, sizes), policy, False, True)
            for profile in PROFILES for s in seeds(n)]


def rank_score(rows) -> float:
    return statistics.mean(r["score"] if r["outcome"] == batch.sim.FINISHED else FAIL_SCORE for r in rows)


def summary(name: str, steps: int, rows) -> dict:
    s = batch.summarise(rows)
    return {"policy": name, "steps": steps, "rank_score": round(rank_score(rows), 3),
            "finished": round(s.finished_share, 3),
            "mean_score": round(s.mean_score, 3) if s.mean_score is not None else "",
            "touches_per_run": round(s.touches_per_run, 3)}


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


def _read(path: str) -> dict:
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        return {r["policy"]: r for r in csv.DictReader(f)}


def table(results: list[dict]) -> str:
    lines = ["| Policy | Steps | Rank score (s) | Finished | Mean score, finished (s) | Touches per run |",
             "|---|---|---|---|---|---|"]
    for r in results:
        mean = f"{float(r['mean_score']):.2f}" if r["mean_score"] not in ("", None) else "-"
        lines.append(f"| {r['policy']} | {r['steps']} | {float(r['rank_score']):.2f} | "
                     f"{float(r['finished']):.0%} | {mean} | {float(r['touches_per_run']):.2f} |")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", help="a training run's folder, e.g. runs/ppo-final")
    ap.add_argument("--mazes", type=int, default=batch.VALIDATION_MAZES, help="validation mazes per profile")
    ap.add_argument("--workers", type=int, default=None)
    args = ap.parse_args(argv)

    start = time.time()
    csv_path = os.path.join(args.run, "validation.csv")
    done = _read(csv_path)
    todo = [("firmware", None, 0)] + [(os.path.relpath(p, args.run), p, steps) for p, steps in policies(args.run)]
    if not todo[1:]:
        raise SystemExit(f"no saved policy in {args.run}")
    fresh = [(name, path, steps) for name, path, steps in todo if name not in done]
    if fresh:
        planned = [(name, steps, job) for name, path, steps in fresh for job in jobs(path, args.mazes)]
        rows = batch.run_batch([j for _, _, j in planned], args.workers)
        for name, path, steps in fresh:
            mine = [r for (n, _, _), r in zip(planned, rows, strict=True) if n == name]
            done[name] = summary(name, steps, mine)
            print(f"{name:40s} rank score {done[name]['rank_score']:7.2f}")
    results = [done[name] for name, _, _ in todo]
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(results)

    best = min(results[1:], key=lambda r: float(r["rank_score"]))
    shutil.copy(os.path.join(args.run, best["policy"]), os.path.join(args.run, "best.zip"))
    from rl import env as rl_env
    from rl import export
    export.write(rl_env.load(os.path.join(args.run, "best.zip")), os.path.join(args.run, "best_policy_net.c"),
                 source=best["policy"])
    text = table(results)
    with open(os.path.join(args.run, "validation.md"), "w") as f:
        f.write(f"Validation of {args.run}, {time.strftime('%Y-%m-%d')}: maze seeds "
                f"{seeds(args.mazes).start}-{seeds(args.mazes).stop - 1}, mixed sizes, the robot's values "
                f"drawn, safe and demon (experiments/validate.py). A failed attempt counts "
                f"{FAIL_SCORE:.0f} s.\n\n{text}\n\nBest: {best['policy']} -> best.zip\n")
    print(f"\n{text}\n\nbest: {best['policy']} ({float(best['rank_score']):.2f} s) -> {args.run}/best.zip")
    print(f"{time.time() - start:.0f} s; next: python -m experiments.evaluate {args.run}/best.zip")


if __name__ == "__main__":
    main()
