# Using mazebot-sim

How to run the simulator, watch the robot, score many attempts and train a
policy. What the project is and what it found is in the
[README](../README.md); how the parts fit together is in
[`DESIGN.md`](DESIGN.md).

## Set up

You need [uv](https://docs.astral.sh/uv/) and a C compiler (`cc`). The
robot's firmware is compiled into a shared library the first time it is
needed.

```
uv sync --extra rl --extra viz        # rl: training; viz: the viewer
```

`uv sync` alone is enough for the simulator and batches.

## Mazes by name

Every tool takes the same names:

| Name | What it is |
|---|---|
| `test:1` … `test:100` | the test mazes: score a finished result, never tune or choose on them |
| `val:1000` … `val:1399` | the validation mazes: choose checkpoints and tune here |
| `track:demo` | a hand-built 7 × 9 maze that has a bit of everything, for showing the robot |
| `track:test` | the comparison track |

A number decides the maze, its size (4 × 4 up to 7 × 9) and the robot's
values drawn for that attempt. `--size 4x4` fixes the size, and
`--measured` uses the robot as measured instead of drawn values. Training
draws its own mazes from seed 100 000 up.

## Watch the robot

```
uv run python -m experiments.view                                     # track:demo, the firmware alone
uv run python -m experiments.view val:1280 --profile demon --start lift
uv run python -m experiments.view track:demo --profile demon --policy runs/ppo/best_demon.zip
```

In the window, space pauses and the right arrow steps one frame.

| Option | Does |
|---|---|
| `--profile safe\|demon\|super` | the run profile |
| `--start lift` | start at the pick-up, or at a time in seconds |
| `--speed 2` | play twice as fast |
| `--policy model.zip` | the learned policy drives the corridors |
| `--compare firmware model.zip` | runs side by side, on one clock; a saved run (`.json.gz`) works too |
| `--titles "Before" "After"` | a title over each run |
| `--save run.gif` | write a GIF (or `.mp4`) instead of opening a window |
| `--fps 20`, `--width 1600`, `--hold 4` | for a saved file: smoothness, size, seconds the result stays |
| `--theme dark` | light text on GitHub's dark page colour |

A saved GIF is cropped to what is drawn and compressed with
[gifsicle](https://www.lcdf.org/gifsicle/) if it is installed
(`brew install gifsicle`). The README's GIFs are made this way; the
commands are in [`reference.md`](reference.md), "README results".

## Score many attempts

```
uv run python -m experiments.batch test --profiles safe,demon               # 200 attempts, about 30 s
uv run python -m experiments.batch val --mazes 50 --profiles demon
uv run python -m experiments.batch test --profiles demon --policy runs/ppo/best_demon.zip
uv run python -m experiments.batch test --profiles demon --policy runs/ppo/best_demon.zip --c
```

Each run is one line in `runs/batch_<name>.csv`: outcome, score, way-back
time, search time and wall touches. `--c` runs the policy as the integer
network in C, as Styrmodul would.

## Try a firmware change

The firmware's `#define`s can be changed without editing it: the library
is rebuilt with them, and rebuilt back when they are gone.

```
MAZEFW_DEFS="-DSM_TURN_SPEED=100u" uv run python -m experiments.batch test --name slow-turns
make -C firmware -s DEFS=                  # back to the defaults
```

A lasting change goes in `firmware/patches/` ([`firmware/README.md`](../firmware/README.md)).

## Train a policy

```
uv run python -m rl.train --steps 7500000 --name ppo        # about an hour on ten cores
uv run python -m rl.train --resume runs/ppo                 # go on from the newest checkpoint
uv run python -m experiments.validate runs/ppo              # choose the best checkpoint per profile
uv run python -m experiments.evaluate runs/ppo/best.zip     # score it on the test mazes
uv run python -m rl.export runs/ppo/best.zip -o policy_net.c  # the weights for Styrmodul
```

A run writes its checkpoints, `progress.csv` and `config.json` to
`runs/<name>/`. Validation writes `best.zip`, `best_safe.zip` and
`best_demon.zip` there.

## Run the tests

```
uv run python -m unittest discover -s tests -t .
uv run ruff check .
```
