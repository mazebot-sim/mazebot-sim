"""A Gymnasium environment: one episode is one competition attempt, with the
robot's real firmware in the loop and a policy driving its corridors.

The firmware runs the attempt as on the robot: it searches, stops and
rotates at nodes, picks the object up, backs out and drives the route back.
Wherever it drives a corridor forward (with its PID between two walls, or
holding its heading with a side open; not braking for an opening, a wall or
the finish, nor on the goal's tape), it asks the policy, every 25 ms
Styrmodul step (firmware/sim_api.c). Each such step is one step here. The
policy builds on the PID: its action corrects the PID's PWM, so an action
of 0 drives as the firmware does. While it drives, demon's active wall
brake is off: the speed up to the firmware's stop at a node is the
policy's (firmware/patches/0003).

Action, two numbers in [-1, 1], corrections to the PID's PWM:
    speed   added to both sides, up to SPEED_MAX PWM
    steer   taken from the left and added to the right, up to the PID's
            own limit (PID_OUTPUT_LIMIT); positive steers left, as the PID's u
Both sides stay forward and between PWM_FLOOR (or the PID's own, if lower)
and 255. The action is rounded to Q12 and applied exactly as policy_pwm()
does on the robot (firmware/policy/policy.c).

Observation (OBS_SIZE floats), only what Styrmodul itself knows, computed
by the same C code that would run there (policy_observe()), Q12 / 4096:
    0-3     left, right, front, rear distance, metres (NO_WALL: nothing in
            range), as last forwarded to Styrmodul. The rear comes in the
            same telemetry frame; Styrmodul's main.c has to keep it
    4-6     left, right, front at the previous policy step
    7       heading error against the corridor's heading, in units of 90°, at most ±2
    8-9     the latest left and right PWM / 255
    10      on the way back
    11-15   the next move on the route back: straight, right, back, left, none
    16      run profile demon (else safe)

Reward, the competition's score with the sign turned (docs/decisions.md):
minus the timed way back in seconds, minus 5 for every wall touch over the
whole attempt, minus SEARCH_TIME_WEIGHT per second of search. An attempt
that does not finish costs FAIL_SCORE in all, as validation ranks it
(experiments/validate.py), or FAIL_PENALTY more than it had cost so far if
that is more: failing early is never cheaper than failing late, so the
policy cannot learn to crash to cut a bad attempt short. A finished episode's
reward is -(score + SEARCH_TIME_WEIGHT * search time), the search counted
from the first policy step (reset()'s info["t"]).
"""
from __future__ import annotations

import random
from typing import ClassVar

import gymnasium as gym
import numpy as np

from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import sim
from mazesim.mazes import TRAIN_SEED_START, draw_size, parse_sizes
from mazesim.params import G05, RobotParams, randomised

PWM_FLOOR = 30                # policy.h POLICY_PWM_FLOOR; guess: well above pwm_start (9)
PWM_MAX = 255
PID_OUTPUT_LIMIT = 127        # policy.h POLICY_STEER_MAX, styrmodul/pid.h: the PID's largest steering
SPEED_MAX = 128               # policy.h POLICY_SPEED_MAX: speed 1.0 adds this to both sides
SEARCH_TIME_WEIGHT = 0.05     # per second of search: not scored, only kept from crawling
# An attempt that does not finish costs FAIL_SCORE in all, at least FAIL_PENALTY
# more than it had cost. Until 2026-12-14 it cost the rest of the 10 minutes
# plus 100, about 650 s: 97 % of the spread of the returns came from the few
# failures, mostly the firmware's own (stuck while searching), and the
# seconds a policy saves were lost in it (docs/decisions.md).
FAIL_SCORE = 120.0            # s, as experiments/validate.py FAIL_SCORE
FAIL_PENALTY = 20.0           # s: failing is never cheaper than going on
COLS, ROWS = 4, 4              # an episode's maze unless sizes are given
TRAIN_SEEDS = 10_000_000      # training mazes: TRAIN_SEED_START + 0..TRAIN_SEEDS-1
NO_WALL = 2.0                 # m: the observation for "nothing in range"
OBS_SIZE = fw.POLICY_OBS
PROFILES = {"safe": fw.PROFILE_SAFE, "demon": fw.PROFILE_DEMON}


def _div_round(num: int, den: int) -> int:
    """policy.c div_round(): to the nearest, halves away from zero."""
    q = (abs(num) + den // 2) // den
    return q if num >= 0 else -q


def to_q12(action) -> tuple[int, int]:
    """The action, clipped to [-1, 1], in Q12 as the robot holds it."""
    return tuple(round(float(np.clip(a, -1.0, 1.0)) * fw.POLICY_ONE) for a in action)


def to_pwm(action, pid_left: int, pid_right: int) -> tuple[int, int]:
    """The PID's PWM corrected by the action: policy_pwm() in policy.c,
    which a test holds this to."""
    speed, steer = to_q12(action)
    d, u = speed * SPEED_MAX, steer * PID_OUTPUT_LIMIT

    def side(pid: int, v: int) -> int:
        return min(PWM_MAX, max(min(PWM_FLOOR, pid), pid + _div_round(v, fw.POLICY_ONE)))
    return side(pid_left, d - u), side(pid_right, d + u)


class MazeEnv(gym.Env):
    """One competition attempt per episode, on a random training maze."""

    metadata: ClassVar[dict] = {"render_modes": []}

    def __init__(self, profiles=("safe", "demon"), p: RobotParams = G05,
                 cols: int = COLS, rows: int = ROWS, max_attempt: float = sim.MAX_ATTEMPT,
                 sizes: str | None = None, randomise: bool = False):
        """sizes: e.g. '4x4-7x9', each episode its maze's size drawn in the
        range (mazesim/mazes.py parse_sizes()); None: always cols x rows.
        randomise: each episode draws the robot's uncertain values anew
        around p (mazesim/params.py RANDOMISED)."""
        self.randomise = randomise
        self.profiles = [PROFILES[name] for name in profiles]
        self.p, self.cols, self.rows, self.max_attempt = p, cols, rows, max_attempt
        self.sizes = parse_sizes(sizes) if sizes else (cols, rows, cols, rows)
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-NO_WALL, NO_WALL, shape=(OBS_SIZE,), dtype=np.float32)
        self._steps = None

    def reset(self, *, seed=None, options=None):
        """options: maze_seed, profile ("safe" or "demon"), cols and rows to
        choose instead of drawing them, e.g. to evaluate on maze seeds 1..100."""
        super().reset(seed=seed)
        options = options or {}
        self.close()
        while True:
            self.maze_seed = int(options.get("maze_seed",
                                             TRAIN_SEED_START + self.np_random.integers(TRAIN_SEEDS)))
            self.profile = (PROFILES[options["profile"]] if "profile" in options
                            else self.profiles[self.np_random.integers(len(self.profiles))])
            c0, r0, c1, r1 = self.sizes                # a fixed size draws nothing: as before
            cols, rows = draw_size(self.np_random, self.sizes) if (c0, r0) != (c1, r1) else (c0, r0)
            self.maze_size = options.get("cols", cols), options.get("rows", rows)
            maze = mz.generate(*self.maze_size, seed=self.maze_seed)
            self.robot = (randomised(random.Random(int(self.np_random.integers(2**62))), self.p)
                          if self.randomise else self.p)
            self._steps = sim.attempt(maze, self.maze_seed, self.profile, p=self.robot,
                                      max_attempt=self.max_attempt, ask=True)
            try:
                decision = next(self._steps)
                break
            except StopIteration:
                # Over without a single corridor step: nothing to learn here.
                if "maze_seed" in options:
                    raise RuntimeError(f"maze {self.maze_seed}: no corridor for the policy") from None
        self._decision = decision
        self._return = 0.0           # the rewards of this episode so far
        info = self._info()
        info["t"] = decision.t       # the search before the first policy step is not in any reward
        return self._obs(decision), info

    def step(self, action):
        prev = self._decision
        try:
            decision = self._steps.send(to_q12(action))
        except StopIteration as done:
            self._steps = None
            return self._end(prev, done.value)
        reward = self._reward(prev, decision.t, decision.touches, decision.t_lift)
        self._return += reward
        self._decision = decision
        return self._obs(decision), reward, False, False, self._info()

    def close(self):
        if self._steps is not None:
            self._steps.close()
            self._steps = None

    def _reward(self, prev: sim.Decision, t: float, touches: int, t_lift: float | None) -> float:
        """From the policy step prev until time t."""
        r = -sim.TOUCH_PENALTY * (touches - prev.touches)
        lift = t_lift if t_lift is not None else t
        r -= SEARCH_TIME_WEIGHT * max(0.0, min(t, lift) - prev.t)    # searching
        r -= max(0.0, t - max(prev.t, lift))                         # the timed way back
        return r

    def _end(self, prev: sim.Decision, result: sim.RunResult):
        t_end = sim.START_AT + result.time
        t_lift = sim.START_AT + result.search_time if result.search_time is not None else None
        reward = self._reward(prev, t_end, result.touches_search + result.touches_return, t_lift)
        if result.outcome != sim.FINISHED:
            cost = -(self._return + reward)          # what the attempt has cost so far
            reward -= max(FAIL_SCORE - cost, FAIL_PENALTY)
        info = self._info()
        info.update(outcome=result.outcome, score=result.score, timed=result.timed, time=result.time,
                    search_time=result.search_time, touches_search=result.touches_search,
                    touches_return=result.touches_return)
        return np.zeros(OBS_SIZE, dtype=np.float32), reward, True, False, info

    def _info(self) -> dict:
        return {"maze_seed": self.maze_seed, "profile": self.profile, "size": self.maze_size}

    def _obs(self, d: sim.Decision) -> np.ndarray:
        return observe(d)


def observe(d: sim.Decision) -> np.ndarray:
    """The observation at a policy step (the module docstring), as the C
    code computed it."""
    return np.asarray(d.features, dtype=np.float32) / fw.POLICY_ONE


class Constant:
    """A stand-in model that always answers the same action, for trying
    the loop before anything is trained: 'constant:SPEED,STEER'."""

    def __init__(self, speed: float, steer: float):
        self.action = np.array([speed, steer], dtype=np.float32)

    def predict(self, obs, deterministic: bool = True):
        return self.action, None


def load(spec: str):
    """A model from a Stable-Baselines3 PPO .zip, or 'constant:SPEED,STEER'."""
    if spec.startswith("constant:"):
        speed, steer = (float(v) for v in spec.split(":", 1)[1].split(","))
        return Constant(speed, steer)
    from stable_baselines3 import PPO  # the rl extra
    return PPO.load(spec, device="cpu")


class Driver:
    """A trained model as sim.run()'s policy, for one run: sees what the
    environment would show it and answers its action, Q12. Deterministic,
    as when evaluating."""

    def __init__(self, model, profile: int):
        self.model, self.profile = model, profile      # the profile is in the observation

    def __call__(self, d: sim.Decision) -> tuple[int, int]:
        action, _ = self.model.predict(observe(d), deterministic=True)
        return to_q12(action)
