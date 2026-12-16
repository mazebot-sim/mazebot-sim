"""Every maze by one name, the same in every tool:

    test:92        maze seed 92 of the test set (seeds 1-100): the score
    val:1050       maze seed 1050 of the validation set (1000-1399): choosing
                   a checkpoint, tuning
    track:demo     a hand-built track (mazesim/tracks.py): demo, test

A seed decides everything about its attempt: the maze, its size (4 x 4 up
to 7 x 9, the largest the team can build) and the robot's uncertain values
(mazesim/params.py RANDOMISED), so every tool and every driver meets the
same attempt. `measured=True` uses the robot as measured instead, and
`size` fixes the size (e.g. "4x4"). A track is driven by the robot as
measured, with seed 1 for the sensor noise and the boards' clocks.

Training draws its mazes from TRAIN_SEED_START up (rl/env.py), so a policy
is never scored on a maze it has seen.
"""
from __future__ import annotations

import random
from dataclasses import dataclass

from . import maze as mz
from . import tracks
from .params import G05, RobotParams, randomised

SETS = {"test": (1, 100), "val": (1_000, 1_399)}   # first and last seed
TRAIN_SEED_START = 100_000
SIZES = "4x4-7x9"            # each seed's size is drawn in this range
TRACK_SEED = 1               # a track's attempt: sensor noise, the boards' clock offsets


@dataclass(frozen=True)
class Attempt:
    """What one attempt runs on: the maze, the run's seed and the robot."""
    name: str
    maze: mz.Maze
    seed: int
    robot: RobotParams


def parse_sizes(text: str) -> tuple[int, int, int, int]:
    """'4x4-7x9' -> (4, 4, 7, 9): the smallest and largest cols x rows; '5x6' -> (5, 6, 5, 6)."""
    small, _, large = text.partition("-")
    (c0, r0), (c1, r1) = ((int(v) for v in part.split("x")) for part in (small, large or small))
    if not (2 <= c0 <= c1 and 2 <= r0 <= r1):
        raise ValueError(f"sizes {text!r}: give cols x rows, or smallest-largest, e.g. 4x4-7x9")
    return c0, r0, c1, r1


def draw_size(rng, sizes) -> tuple[int, int]:
    """cols and rows drawn evenly in the range; rng has randint() (random.Random)
    or integers() (numpy's Generator)."""
    c0, r0, c1, r1 = sizes
    if hasattr(rng, "integers"):
        return int(rng.integers(c0, c1 + 1)), int(rng.integers(r0, r1 + 1))
    return rng.randint(c0, c1), rng.randint(r0, r1)


def size_for(seed: int, sizes: str = SIZES) -> tuple[int, int]:
    """A maze's size, from its seed alone."""
    return draw_size(random.Random(f"size {seed}"), parse_sizes(sizes))


def robot_for(seed: int) -> RobotParams:
    """The robot with its uncertain values drawn, from the seed alone."""
    return randomised(random.Random(f"robot {seed}"))


def seeds(set_name: str, n: int | None = None) -> range:
    """The seeds of a set, all or the first n."""
    if set_name not in SETS:
        raise ValueError(f"no set {set_name!r}; there are {', '.join(SETS)}")
    first, last = SETS[set_name]
    return range(first, last + 1 if n is None else min(first + n, last + 1))


def names(set_name: str, n: int | None = None) -> list[str]:
    """The maze names of a set: 'test' -> ['test:1', ..., 'test:100']."""
    return [f"{set_name}:{s}" for s in seeds(set_name, n)]


def get(name: str, measured: bool = False, size: str | None = None) -> Attempt:
    """The attempt a name stands for (see the module's text)."""
    kind, _, rest = name.partition(":")
    if kind == "track":
        return Attempt(name, tracks.track(rest), TRACK_SEED, G05)
    if kind not in SETS or not rest.isdigit():
        raise ValueError(f"maze {name!r}: give test:N, val:N or track:NAME")
    seed = int(rest)
    first, last = SETS[kind]
    if not first <= seed <= last:
        raise ValueError(f"maze {name!r}: the {kind} set is seeds {first}-{last}")
    cols, rows = size_for(seed, size or SIZES)
    robot = G05 if measured else robot_for(seed)
    return Attempt(name, mz.generate(cols, rows, seed=seed), seed, robot)
