# mazebot-sim

**A simulator for an autonomous maze robot, with the robot's real firmware
in the loop, built from measurements on the robot. We used it to find
what held the robot's competition score back, to fix it in the firmware,
and to train a neural network that drives the corridors in integer
arithmetic on an 8-bit microcontroller.**

<p align="center">
  <img src="docs/images/before-after.gif" alt="A whole attempt on a 6 x 6 maze: before (left), and after the firmware fixes and the AI training (right)" width="800">
</p>

*One whole attempt on a 6 × 6 maze, twice real time: the search (blue),
the pick-up and the timed way back (red). An orange ring marks a wall
touch. Left, the robot's firmware as it was: 29.8 s back and 4 touches,
49.8 s with the penalty. Right, the firmware with the fixes the simulator
found, and the learned policy driving the corridors: 24.7 s, no touches.*

On 100 test mazes that were never used for tuning or training, the
firmware fixes and the learned policy together:

- cut the **score per attempt from 45.8 s to 28.7 s** (−37 %),
- cut **wall touches from 2.0 to 0.4** per finished attempt (−82 %),
- raised the share of **attempts finished from 90 % to 98 %**,
- and made the **way back 2.3 s faster** on average, more where the robot
  drives fastest.

## Why we built it

The robot was built by a team of students in the course TSEA29 at
Linköping University. On the real track, it was hard to make it decide
well in every situation, because the robot never behaved the same way
twice:

- **The sensors do not agree with themselves.** The IR sensors get noisier
  the further away a wall is, and a side reading between 23 and 29 cm can
  mean a wall or an opening. That decides whether the robot sees a junction
  that is not there. The gyro drifts by about 2° a minute, so after a long
  search the robot no longer knows exactly which way is straight.
- **The battery changes the robot.** The same motor command gives a
  different speed as the battery runs down, so braking distances, turns
  and stopping points move from one run to the next.
- **The robot does not drive straight.** At equal power it pulls to the
  right, 24 cm over 3 m at low speed and 39 cm at full speed, and it slides
  sideways a few centimetres when it rotates on the spot. In a dead end,
  the fork's tip swings within a centimetre of the wall.
- **Time on the track is scarce.** One test run takes minutes and shows one
  maze, one battery level and one set of sensor readings. A fix that helps
  in that run can make another run worse, and we would not see it.

A controller tuned by hand on a handful of runs cannot be trusted to work
in every maze. So we moved the robot into a simulator, where a change to
the firmware can be tried on hundreds of mazes in under a minute, with the
robot's uncertain values different in every attempt.

## The task and the rules

The competition follows the course's track and competition specification:

- **The maze** is a tree of 40 ± 2 cm corridors with 90° turns, up to 7 × 9
  cells, and at most one four-way crossing. The robot has never seen it
  before.
- **The goal** is a table at the end of one dead end, with an object on it
  and a tape "T" on the floor in front of it. The robot searches the maze
  until it finds the T, lifts the object with its fork, and drives back out
  through the entrance by the shortest route.
- **The score** is the time from the moment the fork lifts the object
  until the whole robot is past the finish line, **plus 5 s for every wall
  touch** during the whole attempt. The search is not timed, but the
  attempt may take at most 10 minutes. Dropping the object makes it
  invalid.
- **The run profile** is chosen before the start: *safe* drives back at
  two thirds of full power, *demon* at full power with sharper braking.

So the score rewards two things that pull against each other: driving back
as fast as possible, and not touching a wall anywhere.

## The robot and its microcontroller

The robot has two AVR boards and a Raspberry Pi. **Sensormodul** reads five
IR distance sensors, a gyro and an 11-detector tape sensor, filters them
and sends them on every 20 ms. **Styrmodul** runs the state machine that
drives the corridors with a PID controller, stops and rotates at junctions,
remembers the route and picks up the object, every 25 ms. The Pi passes
messages between the two and runs the user interface.

Styrmodul is an **ATmega1284P**, and everything the robot decides has to fit
in it:

| | ATmega1284P |
|---|---|
| CPU | 8-bit AVR, clocked at 8 MHz on the robot |
| Program memory | 128 KB flash |
| Working memory | 16 KB SRAM |
| Arithmetic | no floating-point unit, no divide instruction; an 8 × 8-bit hardware multiply |
| Time per control step | 25 ms, shared with the PID, the state machine and the bus |

## How the simulator works

```
                 ┌──────────────── simulated world (Python) ────────────────┐
  Maze ─walls──► │  Sensor physics            Motion model                  │
                 │  IR: ray → ADC value       PWM + DIR per side → x, y, θ  │
                 │  gyro: rate → raw LSB              ▲                     │
                 │  tape: detectors over T            │                     │
                 └────────┬───────────────────────────┼─────────────────────┘
                          │ raw readings              │ motor commands, fork
                          ▼                           │
       Sensormodul logic (C, 50 Hz)          Styrmodul logic (C, 40 Hz)
       filter, linearise, angle, tape  ──►   state machine + learned policy
                          │   telemetry           ▲
                          └──► Pi link (50 Hz) ───┘
```

- **Built from real measurements.** We measured the robot on the floor:
  speed per motor command, the pull to one side forward and backing,
  rotation rates, the slide when rotating, braking distances, where every
  sensor and the fork sit, and the gyro's drift standing still.
  **34 of the model's values come from these measurements** (27 measured
  directly, 7 derived from them), in nine data files. Every value in
  [`mazesim/params.py`](mazesim/params.py) states its source: measured
  with the date and data file, derived, or an estimate with the
  measurement that would replace it. None is invented.
- **The robot's real firmware in the loop.** The logic of both boards is
  plain C without hardware access, so it is compiled unchanged into a
  shared library and driven from Python. The simulator turns each distance
  into the raw ADC value the sensor would give, and Sensormodul's own code
  filters it, exactly as on the robot. The boards run on their real timing
  (5 ms physics, 20 ms Sensormodul and Pi, 25 ms Styrmodul), with random
  clock offsets between them.
- **A different robot every attempt.** The values we could not measure
  well, and the ones that change on the robot, are drawn anew in every
  attempt: speed (the battery's charge), acceleration and roll-out, the
  pull, the grip when rotating, IR and gyro noise, gyro drift and scale,
  and the tape sensor's levels, 15 values in all. Neither the firmware's
  tuning nor a learned policy can fit one lucky set of guesses.
- **Random mazes by the competition's rules**, 4 × 4 up to 7 × 9 cells, run
  on every core: about 300 attempts in 20 seconds.

## What the simulator found in the firmware

Running thousands of attempts and tracing every failure and wall touch
showed problems that no single run on the track would have shown. Each fix
is a small patch to the robot's own code
([`firmware/patches/`](firmware/patches), with the evidence in
[`firmware/README.md`](firmware/README.md)):

1. **The heading drifted with the gyro.** After 90 s the firmware's idea of
   "straight" was 6° off, after 150 s 11°, so the robot met its turns askew
   and off centre. Its own correction could never see the error. The fix
   measures the real heading from the walls: how far the robot moves
   across the corridor over 20 cm of travel.
2. **The 180° turn in a dead end always went right.** From just right of
   the middle, the fork's tip (18.9 cm from the centre, in a corridor
   20 cm each side) hit the wall. It now turns towards the side with more
   room.
3. **Turns were slower than they had to be.** They now run about 20 %
   faster.
4. **At full speed the corridor PID swung** up to 16° when a wall came
   back, into wall ends the sensors could not see. Its gain no longer
   doubles with the speed.

## Learning to drive

On top of the fixed firmware, a neural network learns to correct the PID
while the robot drives a corridor. Every 25 ms it adds a speed and a
steering correction to the PID's motor commands. The firmware still does
everything else: navigation, stops, turns and the pick-up. An untrained
network outputs zero and the robot drives exactly as the firmware does.

**What it sees:** 17 numbers that Styrmodul already has: the four wall
distances and the three before, the heading error, the last motor
commands, whether it is on the way back, the next move on the route, and
the run profile.

**How it was trained:**

- One training episode is one whole competition attempt in a new random
  maze, with the firmware in the loop and the robot's values drawn anew.
- The reward is the competition score itself: minus the timed way back,
  minus 5 s per wall touch. A failed attempt costs 120 s.
- PPO (Stable-Baselines3) on ten CPU cores, about 2 400 steps a second:
  7.5 million steps, about an hour, with a learning rate that falls to
  zero over the run.
- Training, validation and test use separate mazes. Checkpoints are chosen
  on the validation mazes only; the test mazes score just the chosen one,
  against the firmware on the same mazes.

**Built to run on the robot.** A network trained in Python with floating
point cannot simply be copied onto an ATmega1284P. That set hard limits:

- **Integers only.** The network runs in 16-bit fixed point (Q12, 4096 =
  1.0) in plain C99, with `tanh` from a lookup table that is within one
  Q12 step of the real function.
- **A small network.** It has two hidden layers of 32 neurons, 17 → 32 →
  32 → 2: 1 698 weights, 3.4 KB of flash. One step takes about 90 000
  cycles, some 11 ms of Styrmodul's 25 ms. A network twice as wide would
  cost four times as much and would not fit in the step.
- **Only what the robot knows.** The observation is computed during
  training by the same C function that would run on Styrmodul, from the
  readings it actually has, 20 ms old, not the simulator's true values.
- **On Styrmodul, not the Pi.** Running it next to the motors avoids a bus
  delay between the Pi and the AVR that the simulator does not model.
- **Checked as the robot would run it.** The simulator can drive with the
  exported integer network instead of the Python model, so the score it
  reports is the score of the code the robot would run.

## Results

<p align="center">
  <img src="docs/images/results.png" alt="Bar charts of score per attempt, wall touches, attempts finished and way-back time for each firmware fix and the learned policy" width="900">
</p>

Each bar adds one change to the one above it, on the same 200 attempts
(100 test mazes, each in the safe and the demon profile). Per profile:

| | Safe: score | Safe: touches | Demon: score | Demon: touches | Demon: way back |
|---|---|---|---|---|---|
| Firmware as written | 45.5 s | 1.95 | 46.0 s | 2.12 | 25.3 s |
| Firmware with the four fixes | 30.1 s | 0.28 | 27.6 s | 0.30 | 23.2 s |
| Fixes + learned policy | 30.5 s | 0.31 | 26.9 s | 0.40 | 22.0 s |

Touches are counted per finished attempt. The score counts a failed
attempt as 120 s.

The firmware fixes did most of the work. The learned policy adds a little
on top, and only in demon, where the robot drives fastest: 1.2 s faster on
the way back, for a few more touches. In safe it does not beat the fixed
firmware. Before the fixes, a policy trained the same way improved the
score on the validation mazes from 48.2 s to 40.3 s. Once the firmware drove well, there was much
less left for it to learn.

What else the training taught us:

- **Cost failures the way you rank them.** When a failed attempt cost the
  rest of the ten minutes, 97 % of the spread in the rewards came from a
  few failures, most of them the firmware's own, and the seconds the
  policy could save were lost in that noise. Costing it 120 s, as the
  ranking does, gave better and steadier checkpoints.
- **Let the learning rate fall to zero.** At a constant rate, every run was
  best after 3–4 million steps and then fell apart.
- **Not every change a policy could make is worth it.** Letting it also
  drive into openings saved little time and missed the pick-up more often,
  so we dropped it.

## Limits

Everything above is measured in the simulator. Several of the robot's
values are estimates: braking, the slide when rotating, and the gyro
drift, which was measured only once. Battery level is not modelled as its
own effect; its main effect, the speed, is drawn per attempt. The firmware
patches and the policy have not yet been driven on the real track. Every
patch is written so it applies to the course repository, and the policy
runs in Styrmodul's own C, so the next step is to try both on the robot
and report the difference.

## Built with

Python 3.12, with only the standard library in the simulator core; C99 for
the firmware and the policy; Gymnasium and Stable-Baselines3 for the
learning; matplotlib for the viewer; uv for the environment; unittest and
ruff in CI on GitHub. About 4 300 lines of Python and C besides the
robot's own code, and 155 tests.

## Run it yourself

You need [uv](https://docs.astral.sh/uv/) and a C compiler (`cc`); the
firmware library is built on first use.

```
uv sync --extra rl --extra viz
```

**Watch the robot.** A maze is named by its set and number: `test:1` to
`test:100`, `val:1000` to `val:1399`, or a hand-built track such as
`track:demo`.

```
uv run python -m experiments.view                                   # track:demo, the firmware alone
uv run python -m experiments.view val:1280 --profile demon --start lift
```

Space pauses, the right arrow steps one frame. `--speed 2` plays twice as
fast, and `--compare firmware model.zip` puts two drivers side by side.

**Score many attempts.**

```
uv run python -m experiments.batch test --profiles safe,demon          # 200 attempts, about 30 s
uv run python -m experiments.batch test --profiles demon --policy runs/ppo/best_demon.zip
```

**Train a policy.**

```
uv run python -m rl.train --steps 7500000 --name ppo      # about an hour on ten cores
uv run python -m experiments.validate runs/ppo            # choose the checkpoint
uv run python -m experiments.evaluate runs/ppo/best.zip   # score it on the test mazes
```

**Run the tests.**

```
uv run python -m unittest discover -s tests -t .
```

How the parts fit together, every decision and every measurement are in
[`docs/DESIGN.md`](docs/DESIGN.md), [`docs/decisions.md`](docs/decisions.md)
and [`data/README.md`](data/README.md).

## Authors

<!-- TODO: names and links -->
