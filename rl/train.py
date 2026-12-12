"""Train a policy for the corridors with PPO (Stable-Baselines3).

    uv sync --extra rl
    uv run python -m rl.train --steps 2000000 --name ppo1

One environment per core, each on random training mazes (seed 100 000 and
up, never the evaluation mazes 1..100). Writes to runs/<name>/:
    model.zip               the final policy, for experiments.view and
                            experiments.batch (--policy)
    policy_net.c            the same policy in integers for Styrmodul
                            (rl/export.py)
    checkpoints/            the policy every --save-every steps
    test_track.csv          the comparison track (experiments/test_track.py)
                            run by the policy before training and at every
                            checkpoint: steps, profile, outcome, score, touches
    progress.csv            PPO's own numbers, plus per finished episode
                            window: the share finished and the mean score

Rewards are scaled while training (VecNormalize, rewards only): the policy
sees the observations as they are, so a saved model runs without it.
"""
from __future__ import annotations

import argparse
import csv
import os
from collections import deque

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.logger import configure
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor, VecNormalize

from experiments import runfile, test_track
from mazesim import firmware as fw
from mazesim import sim
from rl.env import Driver, MazeEnv

GAMMA = 0.999        # an attempt is thousands of 25 ms steps; the way back's cost lies far ahead
N_STEPS = 1024       # per environment and update
WINDOW = 100         # finished episodes the logged share and score average over
# The policy's size is the one Styrmodul runs (firmware/policy/policy.h);
# the value network is used in training only and may be larger.
NET_ARCH = {"pi": [fw.POLICY_H1, fw.POLICY_H2], "vf": [64, 64]}


class Outcomes(BaseCallback):
    """Logs the share of the latest WINDOW episodes that finished, and their
    mean score (finished ones only): the numbers the reference uses."""

    def __init__(self):
        super().__init__()
        self.finished = deque(maxlen=WINDOW)
        self.scores = deque(maxlen=WINDOW)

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
        return True


class TestTrack(BaseCallback):
    """The comparison track, driven by the policy as it is, before training
    and every `every` calls: one row per run profile in test_track.csv. A
    second or two per row; any checkpoint can be watched again later with
    experiments.view --track test --policy <checkpoint>."""

    def __init__(self, path: str, profiles, every: int, verbose: int = 0):
        super().__init__(verbose)
        self.path, self.profiles, self.every = path, profiles, every

    def _run(self):
        new = not os.path.exists(self.path)
        with open(self.path, "a", newline="") as f:
            w = csv.DictWriter(f, ["steps", "profile", *test_track.FIELDS])
            if new:
                w.writeheader()
            for profile in self.profiles:
                policy = Driver(self.model, test_track.PROFILES[profile])
                r = test_track.run(profile, policy, trace=False)
                w.writerow({"steps": self.num_timesteps, "profile": profile, **test_track.row(r)})
                if self.verbose:
                    print(test_track.line(f"{self.num_timesteps}", profile, r))

    def _on_training_start(self) -> None:
        self._run()

    def _on_step(self) -> bool:
        if self.n_calls % self.every == 0:
            self._run()
        return True


def save_test_track(model, name: str, profiles, out: str = test_track.OUT) -> None:
    """The trained policy's runs on the comparison track, saved beside the
    firmware's (experiments/test_track.py) to watch with --compare."""
    for profile in profiles:
        r = test_track.run(profile, Driver(model, test_track.PROFILES[profile]))
        path = os.path.join(out, f"{name}-{profile}.json.gz")
        runfile.save(path, r, {"track": test_track.TRACK}, name)
        print(f"{test_track.line(name, profile, r)}  -> {path}")


def make_env(rank: int, profiles):
    def build():
        env = MazeEnv(profiles=profiles)
        env.reset(seed=rank)
        return env
    return build


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--steps", type=int, default=2_000_000, help="policy steps in all")
    ap.add_argument("--envs", type=int, default=os.cpu_count(), help="environments, one per process")
    ap.add_argument("--profiles", default="safe,demon", help="comma-separated: safe, demon")
    ap.add_argument("--name", default="ppo", help="output: runs/<name>/")
    ap.add_argument("--save-every", type=int, default=250_000, help="steps between checkpoints")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args(argv)

    out = os.path.join("runs", args.name)
    os.makedirs(out, exist_ok=True)
    profiles = tuple(args.profiles.split(","))
    envs = SubprocVecEnv([make_env(args.seed * 1000 + i, profiles) for i in range(args.envs)])
    envs = VecNormalize(VecMonitor(envs), norm_obs=False, norm_reward=True, gamma=GAMMA)

    model = PPO("MlpPolicy", envs, n_steps=N_STEPS, batch_size=1024, gamma=GAMMA,
                policy_kwargs={"net_arch": NET_ARCH}, seed=args.seed, device="cpu", verbose=0)
    model.set_logger(configure(out, ["stdout", "csv"]))
    every = max(1, args.save_every // args.envs)
    callbacks = [Outcomes(), CheckpointCallback(every, os.path.join(out, "checkpoints"), "model"),
                 TestTrack(os.path.join(out, "test_track.csv"), profiles, every, verbose=1)]
    model.learn(args.steps, callback=callbacks)
    model.save(os.path.join(out, "model"))
    envs.close()
    save_test_track(model, args.name, profiles)
    from rl import export
    export.write(model, os.path.join(out, "policy_net.c"))
    print(f"written to {out}/model.zip and {out}/policy_net.c")


if __name__ == "__main__":
    main()
