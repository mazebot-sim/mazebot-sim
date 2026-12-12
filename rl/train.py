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
    progress.csv            PPO's own numbers, plus per finished episode
                            window: the share finished and the mean score

Rewards are scaled while training (VecNormalize, rewards only): the policy
sees the observations as they are, so a saved model runs without it.
"""
from __future__ import annotations

import argparse
import os
from collections import deque

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.logger import configure
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor, VecNormalize

from mazesim import firmware as fw
from mazesim import sim
from rl.env import MazeEnv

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
    callbacks = [Outcomes(), CheckpointCallback(every, os.path.join(out, "checkpoints"), "model")]
    model.learn(args.steps, callback=callbacks)
    model.save(os.path.join(out, "model"))
    envs.close()
    from rl import export
    export.write(model, os.path.join(out, "policy_net.c"))
    print(f"written to {out}/model.zip and {out}/policy_net.c")


if __name__ == "__main__":
    main()
