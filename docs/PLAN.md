# Plan

The one plan we both follow. If it is not in this file, it is not planned.

## How we work

- **Tasks** are the checkboxes below. Put your initials on a task before
  starting it, so we never both do the same thing: `- [ ] (JG) ...`.
- **One branch and one pull request per task.** The other person reviews and
  merges. Tick the box in the same pull request that does the work. GitHub
  enforces it: `main` takes no direct pushes, and a pull request merges only
  with green CI and one approval.
- **AI agents** follow [`AGENTS.md`](../AGENTS.md). Review their pull
  requests like any other.
- **Decisions** (a choice someone would otherwise ask about later) go in
  [`decisions.md`](decisions.md), one line each.
- **Measurements** from the robot go in `data/`, listed in
  [`data/README.md`](../data/README.md).
- **Experiment output** (batch runs, checkpoints, videos) goes in `runs/`,
  which git ignores. Copy what is worth keeping to `data/` or `docs/`.
- **Weekly check-in** of 15 minutes: what got done, what is next, what is
  blocking. Update this file during it.

Roles, so the work can run in parallel (swap at least once):

- **A, physics and validation:** sensor and motion models, fitting to `data/`.
- **B, firmware and tools:** firmware in the loop, simulation loop, plots, CI.

## Now: measure the robot while we have it

Only possible while the course runs. Comes before everything else. What we
already have is in [`data/README.md`](../data/README.md); exactly how to
measure each item, how often and in what form, is in
[`data/PROTOCOL.md`](../data/PROTOCOL.md).

Cut down on 2026-12-12 (`docs/decisions.md`): the rest is estimated or
dropped, see `data/README.md`.

- [x] Geometry (A1, A2, A3 positions), pull to one side (B4), backing at
      PWM 90 and 255 (B6), half turns at PWM 100 and 255 (C1, C2)
- [x] Estimates in place of B1, B2, B3, S1, S1b and C3; T1 from the track
      specification
- [x] Estimates for the rest: B4, B6 at PWM 110 and 150, C1 at 145 and
      190, C2, S2, A3 sensor angles. No more measurements

## Milestones

The goal (`decisions.md` 2026-12-12): the best competition score, the timed
way back plus 5 s for every wall touch over the whole attempt, with the
driving learned in the simulator and the robot's own firmware doing the
rest.

### 1. Maze, geometry, motion model

Done when: a robot can drive a commanded path through a random maze and the
simulator reports when it touches a wall.

- [x] Maze generator following the track rules
- [x] Ray and segment geometry
- [x] Motion model from the measured speed line
- [x] Pull to the right in the motion model, from B4 and B6
- [x] Random corridor width 38–42 cm per maze; goal table and T in the
      maze (track rules 2.9, 3.3–3.6)
- [x] Collision between the robot's outline and the walls; push-out,
      touch counting, stuck detection
- [x] Plot of a maze with a driven path

### 2. Sensors and the real firmware in the loop

Done when: the real `state_machine_step()` drives a simulated robot through a
whole maze, search, pick-up and way back, and the run reports its score.

See [`DESIGN.md`](DESIGN.md) for how these fit together. The course
project's firmware is finished and copied into `firmware/vendor/`
(`decisions.md` 2026-12-12).

- [x] Python 3.12 with `uv`
- [x] Decide the open questions at the end of `DESIGN.md`
- [x] Copy `styrmodul/logic`, `sensormodul/logic` and `protocol` into
      `firmware/vendor/`, with the commit hash in `firmware/README.md`
- [x] IR sensors in centimetres, as Sensormodul reports them: rays, range,
      noise, lag (`mazesim/sensors.py`)
- [x] Gyro heading with drift, scale error and noise
- [x] CI on GitHub: ruff, tests, coverage
- [x] `firmware/sim_api.c` and `firmware/Makefile`: one shared library
- [x] `mazesim/firmware.py`: load it with `ctypes`
- [x] IR as ADC values through Sensormodul's linearisation, so the firmware
      gets the same front distance as on the robot (`linearise_front()`
      merges the two front sensors)
- [x] Tape detectors over the goal T and the start/finish line, through
      Sensormodul's tape code: the firmware finds the goal and the finish by
      them
- [x] `mazesim/sim.py`: physics every 5 ms, `state_machine_step()` every
      25 ms, `run()`, `RunResult`: the timed time (from the lift until the
      whole robot is past the finish line), wall touches over the whole
      attempt, the score (timed time + 5 s per touch), finished or why not
      (stuck, 10 minutes, the firmware stopped)
- [x] Reference score: the firmware as it is, in each run profile (safe,
      demon, super demon), over a fixed set of mazes (`docs/reference.md`)
- [x] IR reading lost when the wall is more than ~45° askew (S1b estimate)
- [x] Firmware bugs the simulator finds go in `firmware/patches/` until
      fixed in the course repository: the way back after backing out of
      the goal (`firmware/README.md`)
- [x] `experiments/view.py`: replay a run with graphics, `--save` to GIF/MP4
- [x] CI: add the firmware build

### 3. Many runs

Done when: one command runs N random mazes on all cores and prints the share
finished, the score and the wall touches.

- [x] Batch runner: the same mazes and seeds for every comparison, one
      process per core, results to `runs/` (`experiments/batch.py`)

### 4. Learned driving

Done when: a trained policy finishes mazes it has not trained on, and its
score is set against the firmware's own on the same mazes.

- [x] Gymnasium environment in `rl/`; Gymnasium and Stable-Baselines3 as an
      optional dependency group, `mazesim/` stays standard library
      (`rl/env.py`; the `gym` extra is Gymnasium alone, for CI)
- [x] The policy sets both sides' PWM every 25 ms while the firmware drives
      a corridor (`CORRIDOR_PID`, up to where it slows for a node), searching
      and on the way back. The firmware keeps the rest: which way to go,
      stopping at nodes, rotating on the spot, the pick-up. The action is
      bounded so the policy can only steer, never turn or rotate itself:
      both sides forward, PWM between a floor where the tracks still move
      and 255, and a limited difference between the sides. Every turn stays
      the firmware's 90° or 180° on the spot
- [x] Observations: the IR distances, the heading, the speed, which part of
      the attempt it is in, and on the way back the next move on the route
- [x] Reward: minus the time on the way back, minus 5 s per wall touch over
      the whole attempt, a large penalty for getting stuck, stopping or
      passing 10 minutes
- [x] Mixed maze sizes: training draws 4x4 to 7x9 per attempt, and a
      mixed-size evaluation set with the firmware's reference
      (`experiments/batch.py --sizes`, `docs/reference.md`)
- [x] (JG) Randomise the guessed parameters while training: 15 values drawn
      per attempt (`mazesim/params.py RANDOMISED`, ranges in
      `data/README.md`), and the evaluation sets scored with them drawn per
      seed too (`experiments/batch.py --randomise`, `docs/reference.md`)
- [x] Training script (`rl/train.py`, PPO on all cores) and evaluation on
      the reference mazes (`experiments/batch.py --policy`)
- [x] The policy as Styrmodul would run it: integers in C
      (`firmware/policy/`), its observation computed there for training
      too, export of a trained model (`rl/export.py`), and the simulator
      running the C network (`experiments/batch.py --policy ... --c`)
- [x] Training shows its progress on one line (share finished, score,
      time left), records how it was run (`config.json`) and can go on
      from its last checkpoint (`--resume`)
- [x] Comparison track: the team's largest buildable maze (7 x 9,
      `mazesim/tracks.py`), its runs saved (`experiments/test_track.py`) and
      watched side by side (`experiments/view.py --compare`); training runs
      it before and at every checkpoint (`runs/<name>/test_track.csv`)
- [x] (JG) Why safe gets stuck on the comparison track: gyro drift puts the
      firmware's heading reference ~4° off after ~85 s, and on the long
      straight on the way back the robot meets a corner head on
      (`docs/reference.md`). Not a broad problem: a drift-free gyro
      finishes no more of the mixed-size set
- [x] The finish line: the firmware stopped 200 mm after seeing it, short
      of the 24 cm from tape sensor to rear plus the 8 cm line, so a
      slightly slow robot stopped on it (a fifth of safe's attempts with
      the robot's values drawn). 300 mm (`firmware/patches/0002`); for the
      course repository too
- [x] Training starts with small exploration noise (std 0.14, not 1), and
      the firmware library builds under a lock so parallel workers do not
      break each other's build
- [x] The policy builds on the PID: its action corrects the PID's PWM, so
      it starts at the firmware's level; demon's active wall brake is off
      while it drives (`firmware/patches/0003`), which ends a brake loop
      that timed out most demon attempts
- [x] (JG) One command scores a model against the firmware on all four
      evaluation sets, as the Python model and as the C network
      (`experiments/evaluate.py`, ~5 min)
- [x] (JG) Validation mazes (seeds 1000–1099) to choose a run's best
      checkpoint (`experiments/validate.py` -> `best.zip`), so the test
      mazes 1–100 score only the chosen policy, once
- [x] Validation in two rounds (every checkpoint on 100 mazes, the best on
      300 more) and a choice per profile as well (`best_safe.zip`,
      `best_demon.zip`)
- [x] (JG) The policy also drives with a side open (the firmware's heading
      hold), about half the way back instead of a fifth, and the learning
      rate falls to 0 over the run: the first long run was best at 2.75 M
      steps of 10 M and fell apart after 7.5 M
- [x] (JG) Turns on the spot end straight: a side driven against its own
      motion stops in `reverse_tau` (0.03 s, a guess, B7), not `accel_tau`.
      Out of every turn the backing left side swung the robot on several
      degrees, and demon met the wall accelerating: 5.0 touches per attempt
      on the mixed validation set, 2.0 after; demon now scores best
- [x] (JG) A failed training attempt costs 120 s, as validation ranks it,
      not ~650 s: the failures, mostly the firmware's own, drowned the
      seconds a policy saves, and runs fell apart after 3-4 M steps
- [x] (JG) Styrmodul sets its heading from the walls and turns its 180
      towards the room (`firmware/patches/0004`, `0005`): most touches came
      in the firmware's turns, met askew as the gyro drifted
- [x] (JG) Faster turns, steadier corridors at speed and fewer failures
      (`firmware/patches/0006`, `0007`): demon's way back swung into wall
      ends at PWM 255
- [ ] Train a policy that beats the reference on held-out mazes, also as
      the C network
- [ ] On the robot (the team's call): the policy in Styrmodul, switched on
      by a run profile with the PID kept, and one policy step timed
      (13.0 ms of 25, measured in simavr; in the course repository's branch `ai-policy`, `firmware/README.md`)

### 5. Write-up

- [x] (JG) Every maze by one name in every tool (`mazesim/mazes.py`), and a
      track to show the project on (`track:demo`)
- [x] (JG) README with GIF, the score against the firmware's, and how to run
      everything (`docs/images/before-after.gif`, `docs/images/results.png`,
      `docs/reference.md` "README results")
- [ ] Short report we can both link to from our CVs

### Later

- [ ] Try the policy on the robot; side-by-side video, simulator and real
      robot

Dropped on 2026-12-12 (`decisions.md`): validation against logged runs
(nothing is filmed or logged) and tuning the firmware's parameters.
Dropped on 2026-12-13: the policy deciding how far to back out of the
goal's dead end (`BACK_TO_NODE`).
