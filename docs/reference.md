# Reference score

The firmware's own driving, the score a learned policy has to beat
(milestone 4). Maze seeds 1–100, 4×4 cells, one attempt each per run
profile, searching at PWM 90 (`SM_DEFAULT_SPEED`, what the robot drives
when the GUI sends no speed); firmware from `firmware/vendor` with
`firmware/patches` applied.
Score as the competition counts it: the timed way back plus 5 s per wall
touch over the whole attempt, for finished runs only.

```
uv run python -m experiments.batch --name reference
```

2026-12-12:

| Profile | Finished | Mean score (s) | Median (s) | Touches per run | Not finished |
|---|---|---|---|---|---|
| safe | 99/100 (99%) | 15.22 | 15.31 | 0.26 | lost 1 |
| demon | 90/100 (90%) | 19.42 | 17.59 | 1.44 | lost 2, stuck 8 |
| super | 80/100 (80%) | 20.63 | 19.35 | 2.12 | lost 12, short 2, stuck 6 |

Safe scores best: the faster profiles win time on the way back but lose more
to wall touches (5 s each) than they win. Over the finished runs, the way
back took 14.0 s (safe), 12.4 s (demon) and 10.4 s (super), and the touches
cost 1.3 s, 7.1 s and 10.2 s; almost all of the faster profiles' touches
are on the way back. Rerun after any change to the
model or the firmware; the numbers are only comparable within one version.

Since `firmware/patches/0002` (the finish line, 2026-12-12) the robot
drives on until it is wholly past the line. Before it, the 4 × 4 set read
safe 94, demon 90 and super 70 finished: most of the rest stopped `short`,
a few millimetres to 2 cm before the line. No run that finished before is
slower now, and about half are up to 0.6 s faster: they cross the line
still driving instead of rolling out.

## Mixed sizes

The same, with each maze seed 1–100 its own size from 4×4 up to 7×9, the
largest maze the team can build, drawn from the seed alone
(`experiments/batch.py size_for()`): the set for a policy trained on mixed
sizes (`rl/train.py --sizes`, default 4x4-7x9).

```
uv run python -m experiments.batch --sizes 4x4-7x9 --name reference_mixed
```

2026-12-12:

| Profile | Finished | Mean score (s) | Median (s) | Touches per run | Not finished |
|---|---|---|---|---|---|
| safe | 92/100 (92%) | 38.09 | 32.53 | 1.86 | lost 3, short 1, stuck 4 |
| demon | 86/100 (86%) | 51.51 | 44.57 | 4.67 | lost 3, stuck 11 |
| super | 75/100 (75%) | 64.02 | 59.38 | 5.31 | lost 12, short 5, stuck 8 |

The larger mazes widen the gap: over the finished runs the way back took
29.7 s (safe), 27.7 s (demon) and 37.2 s (super), and the touches cost
8.4 s, 23.8 s and 26.8 s. The means rose since the finish-line patch only
because larger mazes, which take longer, now finish too. Demon's touches cost almost as much as its whole
way back, so there is the most to win in larger mazes.

## Comparison track: safe gets stuck

On the comparison track (`mazesim/tracks.py`) safe gets stuck in 8 of
run seeds 1–10 and demon finishes all 10. Looked into 2026-12-12:

- **Where:** on the way back, heading south down the long straight, where
  the side branch 3' opens to the east at (1, 2). The robot runs 10 cm east
  of the corridor's centre, and its east edge meets the corner where the
  wall starts again at (0.8 m, 0.8 m) head on.
- **Why off centre:** the gyro drifts. After about 85 s the firmware's
  heading reference is some 4° off the corridor (seed 1; the measured drift
  is −2°/min, `data/README.md`, and the model adds a small calibration
  error per run seed, 1–3°/min in all). With one side open the firmware
  drives on that heading alone (`hold_heading()`), and with both walls its
  heading damping pulls against the centring, so the robot runs along the
  east wall (4–9 cm from it) the whole straight. The reference follows the
  gyro only slowly (`SM_HEADING_FOLLOW_DIV`, ~6 s).
- **Why safe and not demon:** demon is off centre too, but less: its edge
  passes the corner by ~2 cm; safe's meets it.
- **Checked:** with a drift-free gyro, safe finishes 10 of 10. Following
  the gyro faster (`SM_HEADING_FOLLOW_DIV` 128, 64, 32) does not help: it
  gets stuck as before, or the search then misses the object.
- **How much it matters elsewhere:** little. On the mixed-size set a
  drift-free gyro changes safe's stuck runs from 4 to 1 and demon's from 11
  to 12, and finishes no more runs (safe 88 → 86, demon 84 → 83; before the
  finish-line patch).
- **The simulator's share:** a robot pressed head on against a corner
  stays put, since contact never turns it. A real one would likely be
  turned aside and go on with a touch. So "stuck" here may be a touch on
  the robot.

## The robot's values drawn

The same sets, with each maze seed also drawing the robot's uncertain values
(`data/README.md`, "Randomised while training"), from the seed alone: how
well the firmware copes when the robot is not quite the model. A policy
trained with `--randomise` (the default) is scored on these too.

```
uv run python -m experiments.batch --randomise --name reference_randomised
uv run python -m experiments.batch --randomise --sizes 4x4-7x9 --name reference_mixed_randomised
```

2026-12-12, 4 × 4:

| Profile | Finished | Mean score (s) | Median (s) | Touches per run | Not finished |
|---|---|---|---|---|---|
| safe | 98/100 (98%) | 17.44 | 17.48 | 0.67 | stuck 1, timeout 1 |
| demon | 92/100 (92%) | 21.23 | 19.41 | 1.85 | lost 2, stuck 5, timeout 1 |
| super | 84/100 (84%) | 24.76 | 21.83 | 2.74 | lost 9, short 2, stuck 4, timeout 1 |

Mixed sizes:

| Profile | Finished | Mean score (s) | Median (s) | Touches per run | Not finished |
|---|---|---|---|---|---|
| safe | 82/100 (82%) | 42.92 | 36.64 | 5.67 | lost 1, missed 1, short 1, stuck 12, timeout 3 |
| demon | 83/100 (83%) | 59.33 | 50.63 | 6.90 | lost 3, missed 1, stuck 10, timeout 3 |
| super | 66/100 (66%) | 74.49 | 64.62 | 7.78 | lost 7, missed 1, short 5, stuck 18, timeout 3 |

Before the finish-line patch these read 80, 90 and 77 (4 × 4) and 64, 70
and 46 (mixed) finished, a fifth of safe's attempts `short`: a robot a few
per cent slower than the model stopped millimetres before the line. Below,
"one value at a time" is from before the patch.

What moves it most, one value drawn at a time on the 4 × 4 set (safe and
demon finished, of 100; as measured 94 and 90):

- The gyro's scale: the firmware times its turns by the gyro alone, so a
  scale error turns every corner wrong. With ±3 % drawn: 84 and 72, with 8
  attempts that never ended. Hence the ±1 % range (`data/README.md`).
- The speed per PWM, the acceleration and the braking: 88–90 for safe,
  mostly `short`. The firmware counts the distance past the finish line
  from its own motor commands, so a robot slower than the model stops
  before it is wholly over the line. Fixed by `firmware/patches/0002`.
- Everything else: within a few runs of the values as measured.
