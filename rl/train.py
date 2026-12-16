"""Train a policy for the corridors with PPO (Stable-Baselines3).

    uv sync --extra rl
    uv run python -m rl.train --steps 2000000 --name ppo1
    uv run python -m rl.train --resume runs/ppo1                 # on to its --steps
    uv run python -m rl.train --resume runs/ppo1 --steps 5000000 # or further

One environment per core, each on random training mazes (seed 100 000 and
up, never the evaluation mazes 1..100), each attempt its maze's size drawn
in --sizes (default 4x4-7x9: the reference's size up to the largest maze
the team can build). A line in the terminal shows how far
it has come, the share of the latest episodes that finished and their mean
score (the reference's numbers), and the time left. Writes to runs/<name>/:
    config.json             how it was trained: the settings, the code's
                            commit, and one entry per session
    model.zip               the final policy, for experiments.view and
                            experiments.batch (--policy)
    vecnormalize.pkl        the reward scaling, to resume from model.zip
    policy_net.c            the same policy in integers for Styrmodul
                            (rl/export.py)
    checkpoints/            the policy and its reward scaling every
                            --save-every steps
    test_track.csv          the comparison track (experiments/test_track.py)
                            run by the policy at the start of each session
                            and at every checkpoint: steps, profile, outcome,
                            score, touches
    progress.csv            PPO's own numbers and the share finished and
                            mean score, per update; a resumed session
                            writes progress_2.csv, progress_3.csv, ...

--resume goes on from the newest checkpoint or final model in the folder,
with the settings in its config.json; --steps is the total to reach, and
--envs may differ. An interrupted run (Ctrl-C, a laptop asleep) loses at
most --save-every steps.

Rewards are scaled while training (VecNormalize, rewards only): the policy
sees the observations as they are, so a saved model runs without it.
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import re
import subprocess
import sys
import time
from collections import deque

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.logger import CSVOutputFormat, Logger
from stable_baselines3.common.utils import LinearSchedule
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor, VecNormalize

from experiments import runfile, test_track
from mazesim import firmware as fw
from mazesim import sim
from mazesim.mazes import SIZES as MIXED_SIZES
from mazesim.mazes import parse_sizes
from rl.env import Driver, MazeEnv

GAMMA = 0.999        # an attempt is thousands of 25 ms steps; the way back's cost lies far ahead
N_STEPS = 1024       # per environment and update
BATCH_SIZE = 1024
WINDOW = 100         # finished episodes the share and score average over
# The policy's size is the one Styrmodul runs (firmware/policy/policy.h);
# the value network is used in training only and may be larger.
NET_ARCH = {"pi": [fw.POLICY_H1, fw.POLICY_H2], "vf": [64, 64]}
# The exploration noise's starting size, as log(std) of each action. SB3's
# default 0 is std 1, as wide as the whole action range: the robot then jerks
# at random 40 times a second, hits walls and stops, and in a trial run
# (2026-12-12) the share finished fell from 61 % to 43 % in 0.5 M steps with
# the noise still at 0.99. -2 is std 0.14: about +-17 PWM per side.
LOG_STD_INIT = -2.0
# The learning rate falls linearly from SB3's default to 0 over --steps. Held
# at 3e-4, the first long run (runs/ppo-final, 2026-12-13) was best on the
# validation mazes at 2.75 M steps and fell apart after 7.5 M: 70 % finished
# against the firmware's 82 %. A resumed run goes on along the same line; a
# larger --steps on resume stretches it, so the rate rises a little again.
LEARNING_RATE = (3e-4, 0.0)       # at the start, at --steps
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Outcomes(BaseCallback):
    """The share of the latest WINDOW episodes that finished, and their
    mean score (finished ones only): logged, and shown on a progress line
    (a terminal only)."""

    def __init__(self, total: int):
        super().__init__()
        self.total = total
        self.finished = deque(maxlen=WINDOW)
        self.scores = deque(maxlen=WINDOW)
        self.bar = None

    def _on_training_start(self):
        from tqdm import tqdm
        self.bar = tqdm(total=self.total, initial=self.num_timesteps, unit="step", unit_scale=True,
                        dynamic_ncols=True, disable=None, smoothing=0.05,
                        bar_format="{percentage:3.0f}% |{bar:20}| {n_fmt}/{total_fmt}  {desc}"
                                   "  {remaining} left")
        self._show()

    def _on_step(self) -> bool:
        for info, done in zip(self.locals["infos"], self.locals["dones"], strict=True):
            if done and "outcome" in info:
                ok = info["outcome"] == sim.FINISHED
                self.finished.append(ok)
                if ok:
                    self.scores.append(info["score"])
        if self.finished:
            self.logger.record("maze/finished", float(np.mean(self.finished)))
        if self.scores:
            self.logger.record("maze/score", float(np.mean(self.scores)))
        if self.bar is not None:
            self.bar.update(self.num_timesteps - self.bar.n)
            if self.n_calls % 50 == 0:
                self._show()
        return True

    def _show(self):
        if self.bar is None:
            return
        if self.finished:
            score = f"  score {np.mean(self.scores):.1f} s" if self.scores else ""
            self.bar.set_description_str(f"finished {np.mean(self.finished):.0%}{score}", refresh=False)
        else:
            self.bar.set_description_str("no episode finished yet", refresh=False)

    def _on_training_end(self):
        self._show()
        self.close()

    def close(self):
        if self.bar is not None:
            self.bar.close()
            self.bar = None


TRACK_COLUMNS = ["steps", "profile", *test_track.FIELDS]


def track_rows(path: str, rows) -> None:
    """Appends rows to test_track.csv, with its header if it is new."""
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, TRACK_COLUMNS)
        if new:
            w.writeheader()
        w.writerows(rows)


class TestTrack(BaseCallback):
    """The comparison track, driven by the policy as it is, at the start of
    a session and with every checkpoint: one row per run profile in
    test_track.csv (appended to, so a resumed run continues it). A row's
    policy is the checkpoint of the same steps; the final model, one update
    later, gets the rows marked "final" (save_test_track()). A second or two
    per row; any checkpoint can be watched again later with
    experiments.view track:test --policy <checkpoint>."""

    def __init__(self, path: str, profiles, every: int, verbose: int = 0):
        super().__init__(verbose)
        self.path, self.profiles, self.every = path, profiles, every

    def _run(self):
        rows = []
        for profile in self.profiles:
            r = test_track.run(profile, Driver(self.model, test_track.PROFILES[profile]), trace=False)
            rows.append({"steps": self.num_timesteps, "profile": profile, **test_track.row(r)})
        track_rows(self.path, rows)

    def _on_training_start(self) -> None:
        self._run()

    def _on_step(self) -> bool:
        if self.n_calls % self.every == 0:
            self._run()
        return True


def save_test_track(model, name: str, profiles, table: str, out: str = test_track.OUT) -> None:
    """The final policy's runs on the comparison track: saved beside the
    firmware's (experiments/test_track.py) to watch with --compare, and the
    "final" rows of test_track.csv."""
    rows = []
    for profile in profiles:
        r = test_track.run(profile, Driver(model, test_track.PROFILES[profile]))
        path = os.path.join(out, f"{name}-{profile}.json.gz")
        runfile.save(path, r, {"track": test_track.TRACK}, name)
        rows.append({"steps": "final", "profile": profile, **test_track.row(r)})
        print(f"{test_track.line(name, profile, r)}  -> {path}")
    track_rows(table, rows)


def make_env(rank: int, profiles, sizes: str, randomise: bool):
    def build():
        env = MazeEnv(profiles=profiles, sizes=sizes, randomise=randomise)
        env.reset(seed=rank)
        return env
    return build


def code_version() -> dict:
    """The commit the code is at, and whether it had changes besides."""
    def git(*a):
        r = subprocess.run(["git", "-C", REPO, *a], check=False, capture_output=True, text=True)
        return r.stdout.strip() if r.returncode == 0 else None
    status = git("status", "--porcelain", "--untracked-files=no")
    return {"commit": git("rev-parse", "--short", "HEAD"), "changed": bool(status) if status is not None else None}


def latest(out: str) -> tuple[str, str | None, int]:
    """The newest saved model in a run folder: its path, its reward scaling
    (None if not saved) and its steps."""
    found = []
    for path in glob.glob(os.path.join(out, "checkpoints", "model_*_steps.zip")):
        m = re.search(r"model_(\d+)_steps\.zip$", path)
        if m:
            steps = int(m.group(1))
            norm = os.path.join(out, "checkpoints", f"model_vecnormalize_{steps}_steps.pkl")
            found.append((steps, path, norm))
    final = os.path.join(out, "model.zip")
    if os.path.exists(final):
        steps = PPO.load(final, device="cpu").num_timesteps
        found.append((steps, final, os.path.join(out, "vecnormalize.pkl")))
    if not found:
        raise SystemExit(f"nothing to resume in {out}")
    steps, path, norm = max(found)
    return path, norm if os.path.exists(norm) else None, steps


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--steps", type=int, default=None, help="policy steps in all (default 2 000 000)")
    ap.add_argument("--envs", type=int, default=os.cpu_count(), help="environments, one per process")
    ap.add_argument("--profiles", default="safe,demon", help="comma-separated: safe, demon")
    ap.add_argument("--sizes", default=MIXED_SIZES,
                    help="maze sizes drawn per attempt, smallest-largest cols x rows")
    ap.add_argument("--randomise", action=argparse.BooleanOptionalAction, default=True,
                    help="draw the robot's uncertain values anew every attempt (mazesim/params.py)")
    ap.add_argument("--name", default="ppo", help="output: runs/<name>/")
    ap.add_argument("--save-every", type=int, default=250_000, help="steps between checkpoints")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--resume", metavar="RUN", help="a run folder to go on from, e.g. runs/ppo1")
    args = ap.parse_args(argv)

    if args.resume:
        out = args.resume
        with open(os.path.join(out, "config.json")) as f:
            config = json.load(f)
        settings = config["settings"]
        steps = args.steps or settings["steps"]
        path, norm, done = latest(out)
        if done >= steps:
            raise SystemExit(f"{out} has {done} steps already; give a larger --steps")
    else:
        out = os.path.join("runs", args.name)
        if os.path.exists(os.path.join(out, "config.json")):
            raise SystemExit(f"{out} exists: --resume {out}, or another --name")
        parse_sizes(args.sizes)                     # a bad range fails here, not in the workers
        settings = {"steps": args.steps or 2_000_000, "profiles": args.profiles.split(","),
                    "sizes": args.sizes, "randomise": args.randomise,
                    "save_every": args.save_every, "seed": args.seed, "gamma": GAMMA,
                    "n_steps": N_STEPS, "batch_size": BATCH_SIZE, "net_arch": NET_ARCH,
                    "log_std_init": LOG_STD_INIT, "learning_rate": list(LEARNING_RATE)}
        config = {"settings": settings, "sessions": []}
        steps, done = settings["steps"], 0
    os.makedirs(out, exist_ok=True)
    session = {"started": time.strftime("%Y-%m-%d %H:%M:%S"), "from_steps": done, "envs": args.envs,
               "command": " ".join(["python -m rl.train", *(argv if argv is not None else sys.argv[1:])]),
               **code_version()}
    config["sessions"].append(session)
    n = len(config["sessions"])

    def save_config():
        with open(os.path.join(out, "config.json"), "w") as f:
            json.dump(config, f, indent=2)
            f.write("\n")
    save_config()

    profiles = tuple(settings["profiles"])
    sizes = settings.get("sizes", "4x4-4x4")      # runs from before sizes were drawn: 4 x 4
    randomise = settings.get("randomise", False)  # runs from before: the values as measured
    seed = settings["seed"]
    # Each session its own environment seeds: a resumed run draws other mazes.
    envs = SubprocVecEnv([make_env(seed * 1000 + done + i, profiles, sizes, randomise) for i in range(args.envs)])
    envs = VecMonitor(envs)
    if args.resume:
        envs = VecNormalize.load(norm, envs) if norm else VecNormalize(envs, norm_obs=False, gamma=GAMMA)
        model = PPO.load(path, env=envs, device="cpu")
        print(f"resuming {out} from {done} steps ({os.path.relpath(path, out)})", file=sys.stderr)
    else:
        envs = VecNormalize(envs, norm_obs=False, norm_reward=True, gamma=GAMMA)
        start, end = settings.get("learning_rate", (3e-4, 3e-4))
        model = PPO("MlpPolicy", envs, n_steps=N_STEPS, batch_size=BATCH_SIZE, gamma=GAMMA,
                    learning_rate=LinearSchedule(start, end, 1.0),
                    policy_kwargs={"net_arch": NET_ARCH, "log_std_init": settings.get("log_std_init", 0.0)},
                    seed=seed, device="cpu", verbose=0)

    log = os.path.join(out, "progress.csv" if n == 1 else f"progress_{n}.csv")
    model.set_logger(Logger(out, [CSVOutputFormat(log)]))
    every = max(1, settings["save_every"] // args.envs)
    callbacks = [Outcomes(steps),
                 CheckpointCallback(every, os.path.join(out, "checkpoints"), "model", save_vecnormalize=True),
                 TestTrack(os.path.join(out, "test_track.csv"), profiles, every)]
    try:
        model.learn(steps - done, callback=callbacks, reset_num_timesteps=False)
    except KeyboardInterrupt:
        callbacks[0].close()
        session["stopped"] = f"interrupted at {model.num_timesteps} steps"
        save_config()
        try:
            envs.close()                 # Ctrl-C reached the workers too
        except Exception:  # noqa: BLE001, S110
            pass
        raise SystemExit(f"\nstopped at {model.num_timesteps} steps; go on with: "
                         f"python -m rl.train --resume {out}") from None
    model.save(os.path.join(out, "model"))
    envs.save(os.path.join(out, "vecnormalize.pkl"))
    envs.close()
    session["stopped"] = f"finished at {model.num_timesteps} steps"
    save_config()
    save_test_track(model, os.path.basename(os.path.normpath(out)), profiles,
                    os.path.join(out, "test_track.csv"))
    from rl import export
    export.write(model, os.path.join(out, "policy_net.c"))
    print(f"written to {out}/model.zip and {out}/policy_net.c")


if __name__ == "__main__":
    main()
