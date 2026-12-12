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
whole maze, shown as a GIF in the README.

See [`DESIGN.md`](DESIGN.md) for how these fit together. Waits for the
course project's firmware to be finished (`decisions.md`); until then, only
the tasks that do not need it.

- [x] Python 3.12 with `uv`
- [x] Decide the open questions at the end of `DESIGN.md`
- [ ] Copy `styrmodul/logic`, `sensormodul/logic` and `protocol` into
      `firmware/vendor/`, with the commit hash in `firmware/README.md`
- [ ] `firmware/sim_api.c` and `firmware/Makefile`: one shared library
- [ ] `mazesim/firmware.py`: load it with `ctypes`
- [x] IR sensors in centimetres, as Sensormodul reports them: rays, range,
      noise, lag (`mazesim/sensors.py`)
- [x] Gyro heading with drift, scale error and noise
- [ ] For the firmware in the loop: the IR ADC curve from the calibration
      tables, and the gyro's raw rate
- [ ] IR reading lost when the wall is more than ~45° askew (S1b estimate)
- [ ] Tape detectors over the goal T
- [ ] `mazesim/sim.py`: the 5 ms clock, `run()`, `RunResult`
- [ ] `experiments/view.py`: replay a run with graphics, `--save` to GIF/MP4
- [x] CI on GitHub: ruff, tests, coverage
- [ ] CI: add the firmware build

### 3. Validation against the track

Done when: a short report shows, per logged run, where the simulator agrees
with the robot and where it does not, in numbers.

- [ ] Replay the logged runs in the simulator
- [ ] Fit the guessed parameters to the measurements
- [ ] Report: stop positions, turn angles, corridor offset, sim vs real

### 4. Statistics over many mazes

Done when: one command runs 1000 random mazes and prints success rate, time
and wall touches.

- [ ] Headless batch runner using all cores, with a fixed seed per run
- [ ] Summary table and plots of the results

### 5. Parameter optimisation

Done when: tuned parameters beat the hand-tuned ones over the batch, and we
know by how much.

- [ ] Choose the parameters and the score (time, wall touches, failures)
- [ ] Optimiser run, and a comparison with the robot's current values

### 6. Reinforcement learning (bonus)

Only once 1 to 5 are done.

- [ ] Gym environment around the simulator
- [ ] Train a policy and compare it with the PID over the same batch

### 7. Write-up

- [ ] README with GIF, results and how to run everything
- [ ] Side-by-side video, simulator and real robot
- [ ] Short report we can both link to from our CVs
