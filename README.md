# mazebot-sim

<p align="center">
  <img src="docs/images/robot.png" alt="The robot" width="360">
</p>

A 2D simulator for a small autonomous maze robot, built to test, tune and
eventually train its controller off the robot, and to check the result back on
the real thing.

The robot (a course project, TSEA29 at Linköping University) explores a maze
of 40 cm cardboard corridors, finds a tape "T", lifts an object off a table
with a fork, and drives back to the entrance by the shortest route. Its
controller runs on an ATmega1284P. The robot's control logic
is copied into `firmware/vendor/` from the course repository, with the commit
it came from, so the simulator builds without access to that repository.

## Idea

1. **Model the robot from measurements** (system identification): speed per
   PWM, acceleration, roll-out, sideways slide when rotating on the spot,
   sensor ranges, noise and lag, gyro drift. Every value in
   `mazesim/params.py` says where it came from.
2. **Run the real firmware in the loop** (software-in-the-loop): the logic of
   both boards is plain C with no hardware access, so the simulator runs the
   same sensor processing and `state_machine_step()` the robot runs.
3. **Learn to drive for the best score**: inside the firmware's run, a
   policy learns to drive the corridors as fast as possible on the way back,
   and without touching the walls on the whole attempt, over thousands of
   random mazes. The score is the competition's: the timed way back plus 5 s
   per wall touch, set against the firmware's own driving.
4. **Back to the robot**: try the result on the real track and report the
   difference honestly.

## Status

Tasks, roles and how we work are in [`docs/PLAN.md`](docs/PLAN.md).

| Milestone | Goal | State |
|---|---|---|
| 1 | Maze generator, robot motion model, geometry | done |
| 2 | Sensors and the real firmware in the loop: a whole attempt and its score | done |
| 3 | Many random mazes on all cores | done |
| 4 | Learned driving for the best score | started |
| 5 | Write-up | |
| later | The policy on the robot | |

## Setup and tests

Python 3.12, managed with [uv](https://docs.astral.sh/uv/) so everyone gets
the same versions (`brew install uv` on macOS):

```
uv sync                                          # creates .venv from uv.lock
uv run python -m unittest discover -s tests -t .
uv run ruff check .                              # lint; do not run ruff format
```

Drive the robot through a random maze and draw it (an SVG in `runs/`):

```
uv run python -m experiments.drive_path --cols 6 --rows 4 --seed 3
```

Run the real firmware through 100 mazes in each run profile (about 20 s on
all cores; the score is in [`docs/reference.md`](docs/reference.md)):

```
uv run python -m experiments.batch
uv run python -m experiments.batch --sizes 4x4-7x9   # mixed sizes, up to the largest maze
```

Watch one run (needs `uv sync --extra viz`; space pauses, the right arrow
steps), or save it as a GIF:

```
uv run python -m experiments.view --maze 6 --profile demon
uv run python -m experiments.view --maze 6 --start lift --save runs/maze6.gif --speed 3
```

The comparison track (the team's largest maze, `mazesim/tracks.py`): save
the firmware's runs before a training, the policy's after (training does it
itself), and watch them side by side:

```
uv run python -m experiments.test_track
uv run python -m experiments.view --track test --start lift \
    --compare runs/test_track/firmware-safe.json.gz runs/test_track/ppo1-safe.json.gz
```

The Gymnasium environment for learned driving (`rl/env.py`, needs
`uv sync --extra gym`, or `--extra rl` with Stable-Baselines3 for training):
one episode is one attempt, and the policy drives the corridors. Train a
policy with PPO on all cores, then score it on the reference mazes and
watch it:

```
uv run python -m rl.train --steps 2000000 --name ppo
uv run python -m rl.train --resume runs/ppo         # after Ctrl-C or a sleeping laptop
uv run python -m experiments.validate runs/ppo                  # choose the best checkpoints -> best*.zip
uv run python -m experiments.evaluate runs/ppo/best.zip        # against the firmware, ~5 min
uv run python -m experiments.view --maze 6 --policy runs/ppo/model.zip
```

A long training runs at about 1 000 steps a second on 10 cores, so 10
million steps take some 3 hours. On a Mac, keep it awake with `caffeinate`;
if it stops anyway, `--resume` goes on from the last checkpoint (every
250 000 steps):

```
caffeinate -i uv run python -m rl.train --steps 10000000 --name ppo-final
```

After training, `experiments/validate.py` scores every checkpoint on the
validation mazes (seeds 1000–1099, ~40 s a checkpoint); the five best by
each choice then run 300 more (1100–1399), since checkpoints next to each
other differ by about what chance moves on 100 mazes. It copies the best
for safe and demon together to `best.zip`, and the best for each profile on
its own to `best_safe.zip` and `best_demon.zip` (the robot chooses its
profile at Start). About an hour for 40 checkpoints. Only those are then
scored on the test mazes 1–100:
`experiments/evaluate.py` runs it on all four evaluation sets (4 x 4 and
mixed sizes, with the robot's values as measured and drawn), as the Python
model and as the C network, and writes `evaluation.md` next to it. Choosing
a checkpoint by the test mazes would make its result look better than it is.

The policy is built to run on the robot's Styrmodul, in integers in C
(`firmware/policy/`). Training writes it as `runs/ppo/policy_net.c`, and
`--c` scores that C network instead of the Python model.

Training draws the robot's uncertain values (speed, acceleration, sensor
noise, gyro and more) anew for every attempt, so the policy cannot fit our
guesses; `--randomise` scores a policy, or the firmware, with them drawn
too (ranges in [`data/README.md`](data/README.md)).


CI on GitHub runs the same checks, plus a coverage report, on every push to
`main` and every pull request.

Add a dependency with `uv add <package>` and commit `pyproject.toml` and
`uv.lock` together.

## Working on it

`main` is protected: every change is a pull request from a branch, and it
merges only with green CI and the other person's approval. Dependabot opens
pull requests for new versions of the GitHub Actions and Python dependencies
once a month. We both work with AI coding agents; their instructions are in
[`AGENTS.md`](AGENTS.md).

## Layout

```
mazesim/       the simulator (maze, geometry, robot model, walls, plot, parameters)
firmware/      building the robot's control logic as a library (milestone 2)
experiments/   validation, batch runs, tuning, training
data/          measurements from the real robot
docs/          the plan, the design and the decision log
tests/         unit tests
```
