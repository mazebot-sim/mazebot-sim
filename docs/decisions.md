# Decisions

One line per decision: date, what, why. Newest last. Change a decision by
adding a new line, not by editing the old one.

| Date | Decision | Why |
|---|---|---|
| 2026-11-20 | Standard library only up to milestone 2 | Fewer moving parts while the core takes shape |
| 2026-11-20 | The plan lives in `docs/PLAN.md` | One place we both follow |
| 2026-11-20 | Experiment output goes in `runs/`, ignored by git | Checkpoints and videos grow to gigabytes |
| 2026-11-21 | A snapshot of the robot's control logic is copied into `firmware/vendor/`, with its commit hash | The course repository is private on LiU's GitLab; both of us must be able to build without it. Use of the code is approved |
| 2026-11-21 | Python 3.12 managed with `uv`; `uv.lock` is committed | Both Macs and CI get exactly the same versions |
| 2026-11-21 | Sensors simulated as raw readings, run through Sensormodul's own code | The lag comes from the real filtering instead of a fitted number; both boards' firmware in the loop |
| 2026-11-21 | A wall touch is +5 s and the run goes on; stuck 5 s ends it | Competition rule 5.4; the score must match how the track is judged |
| 2026-11-21 | Runs are headless and deterministic; `experiments/view.py` replays any run with graphics | Batches as fast as possible, and anything trained can still be watched |
| 2026-11-21 | `firmware/update.sh` wraps the firmware's settings in `#ifndef` when copying, so they can be set with `-D` | Tuning without touching the course repository; same code, same defaults |
| 2026-11-21 | The RL policy replaces only the corridor steering (the PID); the state machine still navigates | A fair comparison with the PID, and far more likely to train |
| 2026-11-21 | No firmware in this repository, and nothing that needs it, until the course project's firmware is finished | It is still changing; a copy now would soon be out of date |
| 2026-11-21 | `main` is protected: pull requests only, green CI and one approval to merge | Both of us, and our AI agents, follow the same review process |
| 2026-11-21 | Dependabot checks GitHub Actions and Python dependencies monthly, grouped into one pull request each | Pinned versions do not update themselves; monthly keeps the noise down |
| 2026-12-04 | The track follows *Ban- och tävlingsspecifikation* ver 1.0 (2026-11-30) instead of 0.1 | The final version: an ~8 cm start/finish line, the object 20 cm from the end wall, an 8 cm T cross bar 5 cm before it |
| 2026-12-04 | Backing gets its own speed factor (`reverse_speed_gain`, 1.0 until B6) instead of the forward speed line | The firmware backs out of the goal's dead end in every profile since 2026-12-03, and backward speed was never measured |
| 2026-12-12 | The simulator ignores the battery level; measurements need not note it | Decided when recording the measurements of 2026-12-12, where it was not noted; speed may still vary a few per cent with it |
| 2026-12-12 | Rotation on the spot has its own turn rate per PWM (`spin_rate_slope`, `spin_pwm_start`) instead of following from `track_width_eff` | Half turns at PWM 100 and 255 need effective track widths of 0.58 and 0.37 m: the skid eats the low PWM values, and one width cannot fit both |
| 2026-12-12 | D1, D2, V2, C4, B7, V3, A4, B0 and B5 are dropped | The robot turns only on the spot (90° and 180°), and these are not needed for the simulator's purpose now; the object and the battery are not modelled |
| 2026-12-12 | B1 (PWM 35 and 170), B2, B3, S1, S1b and C3 are estimated instead of measured; T1 is taken from the track specification (40 ± 2 cm); S3 is not needed, the robot sees the line | Estimates good enough to run on; the derivations are in `data/README.md` |
| 2026-12-12 | Nothing is filmed: V1 and V4 are dropped, and so is the telemetry log the videos needed | Decided when cutting down the measurements |
| 2026-12-12 | The last six (B4 more runs, B6 at 110 and 150, C1 at 145 and 190, C2 with the object, S2, A3 angles) are estimated too: no more measurements | Each could be estimated from what was measured; the derivations are in `data/README.md` |
| 2026-12-12 | Walls are lines with no thickness; the corridor width is the distance between them, drawn per maze after the layout | The cardboard's thickness is unknown and does not change what the sensors see; drawing the width last keeps every seed's layout |
| 2026-12-12 | The start/finish line lies inside the entrance at the maze's edge, and the entrance's side walls go on 30 cm outside | The specification does not say where along the corridor the line lies; figure 1 shows walls beside and past it |
| 2026-12-12 | A wall contact only moves the robot back out, along the shortest way that frees the whole outline; it does not turn it | Enough to count touches and see whether the firmware recovers, as `DESIGN.md` says; a turning push needs friction we have not measured |
| 2026-12-12 | The maze picture is SVG written with the standard library (`mazesim/plot.py`), not matplotlib | The core stays free of matplotlib (`DESIGN.md`) and needs no new dependency; matplotlib waits for the animated viewer |
| 2026-12-12 | Until the firmware drives, `experiments/drive_path.py` drives the route with the true position: turn on the spot at corners, steer on heading between them | Milestone 1's test of motion and walls; it is not a model of the firmware |
| 2026-12-12 | The pull is a curve that grows linearly with speed, the same forward and backing, applied while driving but not when rotating on the spot | The curve grew from 2.87°/m at PWM 90 to 4.85°/m at 255, so a fixed weaker-side factor (a constant curve) cannot fit both; forward and backing differed by less than the spread between runs, so all four runs per PWM are pooled |
| 2026-12-12 | Stuck: 5 s of wall contact while moving under 1 cm and turning under 10° (was 2°) | With the pull, a robot driven head-on into an end wall slides ~8 cm along it into the corner and then keeps turning ~0.85°/s there; at 2° it was never judged stuck |
| 2026-12-12 | Until the firmware is in the loop, the sensors give distances in metres and the heading, as Sensormodul reports them, not ADC values; the 150 ms `sensor_lag` is one pure delay | Sensormodul's linearisation and filtering cannot run without its code (not in this repository yet), and the steering, first a Python PID and then the learned policy, works on distances. The ADC layer goes in front when the firmware arrives |
| 2026-12-12 | The course firmware is finished, so its logic is copied into `firmware/vendor/` (replaces the 2026-11-21 line about waiting) | It no longer changes; the simulator can now run the real code |
| 2026-12-12 | The first copy is from a working copy with comments shortened after `e9daedf`, not from a commit | Its code is identical to `e9daedf` with comments stripped; `firmware/README.md` records it |
| 2026-12-12 | The goal is the best competition score: the timed way back (from the lifted object until the whole robot is past the finish line) plus 5 s for every wall touch over the whole attempt, the search included, within 10 minutes | What the competition judges. Replaces the 2026-11-21 goal of a policy that replaces only the corridor steering and is compared with the PID |
| 2026-12-12 | The policy drives the corridors inside the firmware's run (both sides' PWM, searching and on the way back) and decides how far to back out of the goal's dead end; the firmware keeps the navigation, stopping and rotating at nodes, and the pick-up | As the robot drives today. Turning while driving is the least measured part of the simulator (D1 dropped), while the rotation and the outline against the walls are measured |
| 2026-12-12 | The reference is the firmware's own driving in each run profile, on the same mazes; no separate PID baseline to beat | The score is the result, and the robot as it drives today gives it a scale |
| 2026-12-12 | Validation against logged runs (old milestone 3) and tuning the firmware's parameters (old milestone 5) are dropped; learning no longer waits for them | Nothing is filmed or logged, and the learned driving is the goal |
| 2026-12-12 | The learning code lives in `rl/`, with Gymnasium and Stable-Baselines3 as an optional dependency group | `mazesim/` stays standard library and fast to import |
| 2026-12-12 | `mazesim/firmware.py` runs `make -C firmware` itself the first time it is loaded | Nobody runs a stale library after changing the C code, and the tests need no separate build step; CI also builds it on its own to show compiler warnings |
