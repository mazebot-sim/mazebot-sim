# Design

How the simulator works, from a random maze to a result, and how we build
it. The tasks are in [`PLAN.md`](PLAN.md); choices still open are at the end
of this file.

## One run

A run puts the simulated robot at the entrance of a maze, presses Start, and
lets the real firmware drive until it is back out with the object, fails, or
runs out of time. Everything else (validation, statistics, tuning, learning)
is many runs.

```
                 ┌──────────────── simulated world (Python) ────────────────┐
  Maze ─walls──► │  Sensor physics            Motion model                  │
                 │  IR: ray → ADC value       PWM + DIR per side → x, y, θ  │
                 │  gyro: rate → raw LSB              ▲                     │
                 │  tape: detectors over T            │                     │
                 └────────┬───────────────────────────┼─────────────────────┘
                          │ raw readings              │ motor_output_t, fork
                          ▼                           │
       Sensormodul logic (C, 50 Hz)          Styrmodul logic (C, 40 Hz)
       filter, linearise, angle, tape  ──►   state_machine_step()
                          │   telemetry           ▲
                          └──► Pi link (50 Hz) ───┘
```

The two C boxes are the robot's own code, unchanged except for the fixes in
`firmware/patches/` that are not yet in the course repository. The
simulator replaces what is around them: the hardware, the Pi's forwarding,
and the world.

## The parts

### Maze (`mazesim/maze.py`, exists)

Random mazes following the track rules: 40 cm cells (corridor width
random per maze, 38–42 cm), a tree, at most one
four-way crossing, the goal at a dead end. A seed gives the same maze every
time. Walls are line segments.

### Motion model (`mazesim/robot.py`, exists)

Each side follows its commanded speed (from the measured speed line) with a
first-order lag; driving, it pulls to the right on a curve that grows with
speed (measured forward and backing, 2026-12-12); rotation on the spot can
slide sideways; backing has its
own speed factor until it is measured (B6), since the firmware backs out of
the goal's dead end in every profile (since 2026-12-03). Collision
(`mazesim/walls.py`, exists): the robot's outline, two rectangles from
`params.py` (the body and the fork), against the wall segments.

### Sensor physics (`mazesim/sensors.py`, exists in centimetres)

Until the firmware is in the loop, `sensors.py` gives what Sensormodul
reports instead (decisions.md 2026-12-12): each IR distance in metres or
"no wall", from a ray, with noise growing with the distance squared, each
sensor measuring at its own period and reported `sensor_lag` late; and the
heading since the start, with the gyro's drift, scale error and noise. The
ADC layer below is what the firmware will need.

The simulator produces what the sensor board's ADC and gyro would read, not
finished centimetres, so Sensormodul's real filtering and linearisation run
on them and the lag appears by itself instead of being a fitted 150 ms.

- **IR:** a ray from each sensor's position (A3) to the nearest wall, turned
  into an ADC value by the sensor's curve, plus noise. First version: the
  inverse of Sensormodul's own calibration tables; later, the curve measured
  in S1. Each sensor holds its value between its own measurements
  (GP2Y0A41: ~16 ms, GP2Y0A02: ~38 ms, data sheets). Five sensors: left,
  right, front-left and rear short range, front-right long range.
- **Gyro:** the true turn rate in raw units (15.625 mdeg/s per LSB), plus a
  bias that drifts (−2°/min) and noise (S2), and a scale error (C3). The run
  starts with the robot standing still for 2 s, as on the robot, so the
  firmware calibrates the bias.
- **Tape:** 11 detectors (positions from A3, ~11 cm wide in all) over the
  floor; a detector over tape (the goal T or the 8 cm start/finish line)
  reads high, otherwise low. The line's short length is what makes the
  finish hard to hit, so the detectors' spacing and the line's ends must be
  exact.
- **Rear IR:** a fifth IR sensor at the back (fitted 2026-11-27), like the
  side sensors. The firmware does not use it yet, but it is in the
  telemetry, so it is simulated with the others.

### Firmware in the loop (`firmware/`, `mazesim/firmware.py`)

- `firmware/vendor/` holds a copy of `styrmodul/logic`, `sensormodul/logic`
  and `protocol` from the course repository; `firmware/README.md` records the
  commit and `firmware/update.sh` copies a newer one.
- `firmware/sim_api.c` is a thin layer with a few plain functions, so Python
  never needs to know the layout of the C structs:
  `sim_new()`, `sim_free()`, `sim_start(speed, profile)`,
  `sens_step(raw readings)` and `sens_telemetry()`, `pi_forward()`,
  `ctrl_step() → motors, fork, phase, lifted, state` (exists).
  It does what the two `main.c` files do around the logic, and nothing more;
  compare them when updating the vendored copy.
- `firmware/Makefile` builds one shared library (`.dylib` on macOS, `.so` on
  Linux) with plain `cc`. `mazesim/firmware.py` loads it with `ctypes`.
- Many robots can run in one process: all firmware state lives in structs,
  none in globals.

### Timing (`mazesim/sim.py`)

An integer clock in steps of 5 ms, so every rate is exact:

| What | Every | Note |
|---|---|---|
| Motion model, collisions | 5 ms | |
| Sensormodul | 20 ms | |
| Pi reads Sensormodul, writes Styrmodul | 20 ms | |
| Styrmodul `state_machine_step()` | 25 ms | |

The three boards run on their own clocks, so each run starts them at random
offsets from each other (from the run's seed). Sensor lag then varies from
run to run as it does on the robot.

### Competition rules the simulator follows

From the course's *Ban- och tävlingsspecifikation* ver 1.0 (2026-11-30,
reviewed; the approval line is still empty). Section numbers in brackets.
Track measures are constants in `mazesim/maze.py`.

- Corridors 40 ± 2 cm [2.9]: each maze gets a random width in that range.
  A tree [2.8], 90° turns only [2.10], at most one four-way crossing [2.11],
  no U over one cell (the firmware rules it out), so some cells stay unused;
  the entrance leads straight in.
- The start and finish line is one tape line across the entrance, **about
  8 cm long and centred**, not the corridor's full width: it must be
  narrower than the robot's ~11 cm tape sensor [2.6, figure 1]. Sensormodul
  reports it only when at least 5 of the 11 detectors see tape, so the robot
  must cross within about ±3 cm of the corridor's middle or miss the line.
  The simulator must model this; the firmware holds the robot 2 cm left of
  the middle (`SM_CENTRE_LEFT_CM`).
- The robot starts wholly behind the start line, pointing in [4.1].
- The object sits on a table in the middle of a dead end's end, the same
  distance from three walls: 20 cm from the end wall in a 40 cm corridor
  [3.3, figure 2]. A tape T, its cross bar 8 cm wide and centred, lies a
  fork's length (~5 cm) before the object, the cross bar nearest it
  [3.4–3.6]. The firmware drives on 5 cm past the cross bar before lifting.
- **Timed** from the moment the fork alone holds the object up [4.2, 4.3]
  until the whole robot has passed the finish line [4.4]. The search is not
  timed, but the whole attempt may take at most 10 minutes [4.5].
- **+5 s each time the robot or the object touches a wall** [5.4]. The rule
  does not limit this to the return, so touches during the search count too.
- Dropping the object makes the attempt invalid [5.5].

### Wall contact

A touch is a penalty, not the end of the run, so the simulator has to let
the robot carry on after one, as on the track:

- The robot's outline, plus the fork and object once lifted, is checked
  against the walls every 5 ms.
- On contact the robot is pushed back out of the wall and its speed into the
  wall is removed, so it slides along it. Crude, but enough to see whether
  the firmware recovers; the scraping itself is not validated.
- A **touch** is counted when contact starts after at least 0.5 s without
  contact, roughly how a judge would count "each time".
- A robot pressed against a wall without moving for 5 s is **stuck**, and
  the run ends.

### The result of a run (`mazesim/sim.py`)

`run(maze, seed, profile, speed, params, trace=False) → RunResult` (exists):

- **outcome:** `finished`, or why not: `short` (the firmware said done
  short of the line), `missed` (lifted without the object), `stuck`,
  `lost` (the firmware stopped: lost, turn limit), `dropped` (fork lowered
  while carrying), or `timeout` (10 minutes)
- **score**, as the competition counts it: timed return + 5 s × touches;
  only for `finished`
- **touches** (search and return separately), timed return, search time
- **trace**, only when asked for: position, heading, telemetry, motors and
  state every tick

### Fast without graphics, a viewer to watch

The simulator core (`mazesim/`) never imports matplotlib; batches, tuning
and training run without drawing and without a trace. What keeps it fast:

- **Only nearby walls** go into the ray and collision checks (a lookup by
  cell), not all of the maze's walls. Rays are the most frequent work.
- **One run per core** (`multiprocessing`), the same seeds for every
  comparison.
- **Stop early:** a run ends as soon as its outcome is known.
- **Measure before optimising:** `cProfile` on one run. If Python is still
  too slow, the motion and ray code moves to C next to the firmware.

To watch a result, `experiments/view.py` reruns one maze with the trace on
and animates it (matplotlib): the maze, the robot outline, the sensor rays,
the firmware state and the path, with pause and step. A run is fully decided
by its maze seed, run seed and parameters, so anything from a batch, a
tuning result or a trained policy can be replayed exactly without saving
traces; `--save run.mp4` writes a video instead. A saved GIF is cropped
to what is drawn and compressed with gifsicle when it is installed
(`brew install gifsicle`); `--fps` and `--width` trade smoothness and
sharpness for size.

## Validation (dropped 2026-12-12: nothing is filmed or logged)

1. Log the robot on the track: telemetry from the GUI plus a video from
   above. The GUI does not log to file yet; adding a CSV log comes first.
2. Rebuild the logged track as a maze, start the simulator in the same place,
   and run.
3. Compare: where it stopped before walls and at openings, angles after
   turns, offset from the centreline in corridors, the telemetry itself.
4. Fit the guessed parameters (`accel_tau`, `track_width_eff`,
   `rotation_left_gain`, sensor noise) until it agrees, and report what
   still does not, in numbers.

## Many runs (milestones 3 and 4)

- **Mazes by name** (`mazesim/mazes.py`): `test:N` (seeds 1-100, the
  score), `val:N` (1000-1399, choosing and tuning) and `track:NAME` (the
  hand-built tracks, `demo` for showing the project). A seed decides the
  maze, its size and the robot's uncertain values, so every tool runs the
  same attempt for the same name; training draws from 100 000 up.
- **Batch** (`experiments/batch.py`): a set or single mazes by name, the
  same for every comparison, one process per core, results to `runs/` as
  CSV. Output: share
  of finished runs, score, wall touches, and why the others failed.
- **Tuning** (`experiments/tune.py`, dropped 2026-12-12): the firmware's `#define`s become
  compile-time options (`-DSM_APPROACH_CM=55`; `update.sh` wraps each in
  `#ifndef` when it copies the code), one library per parameter set, cached
  by its values. An optimiser (Optuna) picks the values; the
  score is the competition score over the batch, with failed runs counted
  as a large penalty.
- **Learning** (`rl/`, milestone 4): a Gymnasium environment around a whole
  attempt with the firmware in the loop. While the firmware drives a
  corridor, the policy corrects the PID's PWM every 25 ms (speed and
  steering added to the PID's own, so no correction drives as the firmware
  does), searching and on the way back; the firmware keeps the navigation,
  stopping and rotating at nodes, backing out of the goal's dead end, and
  the pick-up. The policy drives in `CORRIDOR_PID`, forward, not while
  the firmware brakes for an opening, a wall or the finish, nor on the
  goal's tape: between two walls it corrects the PID, with a side open the
  firmware's heading hold (`firmware/sim_api.c`, `ctrl_step_policy()`). While it drives, demon's active wall brake is off
  (`firmware/patches/0003`): the speed up to the firmware's stop at a node
  is the policy's. The firmware's distance estimates count from its
  motor commands, so the distances it counted at the end of a policy step
  are redone with the policy's PWM, as on a robot that runs the policy.
  `sim.attempt()` is `sim.run()` as a generator, so the environment can
  hand each step's action in. Reward: the competition score, the timed way
  back plus 5 s per wall touch over the whole attempt, with a small weight
  on the search time; an attempt that does not finish costs 120 s in all,
  as validation ranks it, and at least 20 s more than it had cost, so
  failing early never pays (`rl/env.py`).
  Training (`rl/train.py`): Stable-Baselines3 PPO on the CPU, one
  environment per core, rewards scaled while training only. Each run
  folder keeps a `config.json` (settings, commit, one entry per session),
  and `--resume` goes on from its newest checkpoint. Each attempt draws
  the robot's uncertain values anew (`mazesim/params.py RANDOMISED`), so
  the policy cannot fit the guesses. The best checkpoint is chosen on
  validation mazes (seeds 1000–1399, `experiments/validate.py`), one for both profiles and one per profile; the test
  mazes 1–100 then score only that one (`experiments/evaluate.py`). The policy is
  built to run on Styrmodul: a 32 + 32 network in integers in C
  (`firmware/policy/`), whose observation is computed by the same C from
  Styrmodul's own state during training; `rl/export.py` writes a trained
  model as that network, and the simulator can drive with it. Its score is
  set against the firmware's own driving on the same mazes
  (`experiments/batch.py --policy`). (Decided 2026-12-12;
  before, the policy replaced only the PID.)

## Layout

```
mazesim/
  params.py     measured parameters, each with its source (exists)
  maze.py       maze generator (exists)
  tracks.py     hand-built tracks by name: `test`, the comparison track, and `demo` (exists)
  mazes.py      every maze by one name: test:N, val:N, track:NAME (exists)
  geometry.py   rays and segments (exists)
  robot.py      motion model and outline (exists)
  sensors.py    IR and gyro in centimetres and degrees (exists)
  raw.py        IR, gyro, tape as the hardware gives them to Sensormodul (exists)
  firmware.py   ctypes wrapper of the firmware library (exists)
  sim.py        the clock, run(), RunResult (exists)
  walls.py      wall contact, touches, stuck (exists)
  plot.py       a maze and a driven path as SVG (exists)
firmware/
  vendor/       copy of the robot's logic and protocol
  sim_api.c     the layer Python calls
  patches/      fixes not yet in the course repository, applied when building
  Makefile, update.sh, README.md
experiments/    drive_path.py, batch.py, view.py, test_track.py, runfile.py,
                validate.py, evaluate.py, results_chart.py, network_figure.py (exist)
rl/             env.py, train.py: Gymnasium environment and training (milestone 4)
data/           measurements (see data/README.md)
runs/           output, ignored by git
tests/
```

## Open decisions

When decided, move it to [`decisions.md`](decisions.md).

1. **Telemetry rate for validation.** The GUI receives 10 Hz. Enough for
   positions (the video gives those), thin for turns. *Decide after the
   first logged run* whether a faster log is needed.
