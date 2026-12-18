# Reference score

The firmware's own driving, the score a learned policy has to beat
(milestone 4). Maze seeds 1–100, 4×4 cells, one attempt each per run
profile, searching at PWM 90 (`SM_DEFAULT_SPEED`, what the robot drives
when the GUI sends no speed); firmware from `firmware/vendor` with
`firmware/patches` applied.
Score as the competition counts it: the timed way back plus 5 s per wall
touch over the whole attempt, for finished runs only.

```
uv run python -m experiments.batch --size 4x4 --measured --name reference
```

2026-12-16, with `firmware/patches/0004`-`0007` (the heading from the walls, the 180 towards the room, faster turns, a steadier PID):

| Profile | Finished | Mean score (s) | Median (s) | Touches per run | Not finished |
|---|---|---|---|---|---|
| safe | 100/100 (100%) | 13.24 | 13.56 | 0.04 | - |
| demon | 100/100 (100%) | 11.39 | 11.22 | 0.10 | - |
| super | 100/100 (100%) | 15.17 | 13.49 | 1.36 | - |

With 0004 and 0005 only: safe 100 % 14.11 s 0.08 touches, demon 98 %
12.71 s 0.24, super 100 % 13.67 s 1.06. Super demon, never tuned on, got
slower with 0006 and 0007. Before 0004 (2026-12-13, with `reverse_tau`, `data/README.md` B7): safe
100 % 14.42 s 0.14 touches, demon 98 % 12.83 s 0.27, super 99 % 13.62 s
1.05. The 4 × 4 mazes are short, and the gyro drifts little in them.


Demon scores best: over the finished runs the way back took 13.7 s (safe),
11.6 s (demon) and 8.4 s (super), and the touches cost 0.7 s, 1.3 s and
5.3 s.

Before `reverse_tau` (2026-12-12), a side driven against its motion slowed
as slowly as any (`accel_tau`, 0.16 s): out of every turn on the spot the
left side, still backing, swung the robot on past the corridor, and the
faster profiles met the wall accelerating out of it. Safe then scored best
(safe 99 % 15.22 s 0.26 touches, demon 90 % 19.42 s 1.44, super 80 % 20.63
s 2.12), the touches costing demon 7.1 s of its 19.4. The value is a guess
set so the turns end straight (`docs/decisions.md`); the ranking of the
profiles hangs on it, so it is the first thing to measure. Rerun after any change to the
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
(`mazesim/mazes.py`): the set for a policy trained on mixed sizes
(`rl/train.py --sizes`, default 4x4-7x9).

```
uv run python -m experiments.batch --measured --name reference_mixed
```

2026-12-16, with `firmware/patches/0004`-`0007`:

| Profile | Finished | Mean score (s) | Median (s) | Touches per run | Not finished |
|---|---|---|---|---|---|
| safe | 99/100 (99%) | 28.41 | 27.34 | 0.18 | lost 1 |
| demon | 99/100 (99%) | 24.55 | 22.66 | 0.29 | lost 1 |
| super | 99/100 (99%) | 36.81 | 34.62 | 3.90 | lost 1 |

With 0004 and 0005 only: safe 95 % 30.11 s 0.28 touches, demon 92 %
28.14 s 0.72, super 93 % 33.31 s 2.86. Before 0004 (2026-12-13, with `reverse_tau`): safe 90 % 34.39 s 1.60
touches, demon 90 % 32.55 s 1.80, super 89 % 36.66 s 3.74.


Over the finished runs the way back took 28.5 s (safe), 24.7 s (demon) and
18.7 s (super), and the touches cost 5.9 s, 7.9 s and 17.9 s. Before
`reverse_tau` (2026-12-12): safe 92 % 38.09 s, demon 86 % 51.51 s with 4.67
touches per run, super 75 % 64.02 s.

## Comparison track: safe gets stuck

On the comparison track (`mazesim/tracks.py`) safe gets stuck in 8 of
run seeds 1–10 and demon finishes all 10 (2026-12-13 with `reverse_tau`:
9 and 10). Looked into 2026-12-12:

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
trained with `--randomise` (the default) is scored on these too. Since
2026-12-16 the last of the four, mixed sizes with the values drawn, is what
every tool runs unless told otherwise (`mazesim/mazes.py`).

```
uv run python -m experiments.batch --size 4x4 --name reference_randomised
uv run python -m experiments.batch --name reference_mixed_randomised
```

2026-12-16, with 15 values drawn (`accel_tau` up to 0.20 s, `reverse_tau`
0.02–0.06 s) and `firmware/patches/0004`-`0007`, 4 × 4:

| Profile | Finished | Mean score (s) | Median (s) | Touches per run | Not finished |
|---|---|---|---|---|---|
| safe | 100/100 (100%) | 14.08 | 14.01 | 0.19 | - |
| demon | 100/100 (100%) | 11.89 | 12.01 | 0.22 | - |
| super | 99/100 (99%) | 16.71 | 15.64 | 1.69 | lost 1 |

Mixed sizes:

| Profile | Finished | Mean score (s) | Median (s) | Touches per run | Not finished |
|---|---|---|---|---|---|
| safe | 99/100 (99%) | 29.23 | 27.19 | 0.32 | lost 1 |
| demon | 97/100 (97%) | 24.73 | 23.64 | 0.42 | lost 1, stuck 2 |
| super | 96/100 (96%) | 39.33 | 37.09 | 4.36 | lost 2, stuck 2 |

With 0004 and 0005 only: 4 × 4 safe 99 % 14.83 s 0.25 touches, demon 96 %
13.04 s 0.34, super 98 % 13.94 s 1.05; mixed safe 97 % 32.70 s 0.77, demon
90 % 28.85 s 1.08, super 93 % 32.59 s 3.01.

Before the patches (2026-12-13): 4 × 4 safe 99 % 16.09 s 0.44 touches,
demon 97 % 13.93 s 0.51, super 97 % 14.95 s 1.28; mixed safe 92 % 39.07 s
3.20, demon 88 % 35.88 s 3.39, super 90 % 39.32 s 5.08.

Before `reverse_tau` (14 values drawn): 4 × 4 safe 100 % 16.28 s, demon
95 % 18.66 s, super 84 % 19.44 s; mixed safe 89 % 54.02 s, demon 83 %
49.87 s, super 71 % 65.69 s.

Before the finish-line patch (2026-12-12, 17 values)
these read 80, 90 and 77 (4 × 4) and 64, 70 and 46 (mixed) finished, a
fifth of safe's attempts `short`: a robot a few per cent slower than the
model stopped millimetres before the line.

What moves it, one value drawn at a time (2026-12-13, after the patch,
before `reverse_tau`, with the ranges before `accel_tau` was narrowed; safe and demon finished of 100
and their mean score, mixed sizes; as measured 92 % 38.1 s and 86 % 51.5 s):

- The gyro's scale: 85 % and 76 %. The firmware times its turns by the
  gyro alone, so a scale error turns every corner wrong; with ±3 % drawn
  (2026-12-12, 4 × 4) 84 and 72, with attempts that never ended. Hence the
  ±1 % range (`data/README.md`).
- The gyro's drift and noise: demon 80 % and 82 %.
- The acceleration: demon's mean 60.8 s, 9 s slower; drawn up to 0.25 s
  then, now up to 0.20 s.
- Everything else within a few attempts of the values as measured, which
  is the spread of a chaotic run; `reverse_speed_gain`, `ir_lost_angle_deg`
  and `tape_low` changed no attempt at all and are no longer drawn.

## README results

The chart `docs/images/results.png` and the table below it (2026-12-16;
the README shows demon alone, see below): the test mazes, values drawn,
safe and demon, each firmware patch from 0004 on switched on in turn, then
the learned policy (`runs/steady`, the checkpoint chosen per profile).

```
H="-DSM_WALL_HEADING_MM=0u"; R="-DSM_ROTATE_180_SIDE_CM=100"
T="-DSM_TURN_SPEED=100u -DSM_TURN_MAX_SPEED=145u"
P="-DSM_KP_REF_SPEED=130u -DSM_HEADING_DAMP_DDEG_PER_STEP=3 -DSM_RETURN_FRONT_STOP_CM=18u"
MAZEFW_DEFS="$H $R $T $P" uv run python -m experiments.batch test --profiles safe,demon --name readme_s0
MAZEFW_DEFS="$R $T $P" uv run python -m experiments.batch test --profiles safe,demon --name readme_s1
MAZEFW_DEFS="$T $P" uv run python -m experiments.batch test --profiles safe,demon --name readme_s2
MAZEFW_DEFS="$P" uv run python -m experiments.batch test --profiles safe,demon --name readme_s3
make -C firmware -s DEFS=
uv run python -m experiments.batch test --profiles safe,demon --name readme_s4
uv run python -m experiments.batch test --profiles safe --name readme_ai_safe \
    --policy runs/steady/checkpoints/model_1875000_steps.zip
uv run python -m experiments.batch test --profiles demon --name readme_ai_demon \
    --policy runs/steady/checkpoints/model_4875000_steps.zip
uv run python -m experiments.results_chart docs/images/results.png
```

| | Score per attempt | Finished | Touches per finished | Way back |
|---|---|---|---|---|
| Firmware as written | 45.8 s | 90 % | 2.03 | 27.3 s |
| + 0004 heading from the walls | 39.1 s | 94 % | 1.26 | 27.2 s |
| + 0005 180 towards the room | 36.6 s | 94 % | 0.80 | 26.9 s |
| + 0006 faster turns | 32.8 s | 96 % | 0.72 | 25.1 s |
| + 0007 steadier corridor PID | 28.9 s | 98 % | 0.29 | 25.6 s |
| + learned policy | 28.7 s | 98 % | 0.36 | 25.1 s |

The README shows demon alone (2026-12-17). The same 100 test mazes, the
firmware steps rerun with the commands above and `--profiles demon`:

| Demon | Score per attempt | Finished | Touches per finished | Way back |
|---|---|---|---|---|
| Before 0004-0007 (with 0001-0003) | 46.0 s | 88 % | 2.12 | 25.3 s |
| + 0004 heading from the walls | 39.6 s | 91 % | 1.37 | 24.8 s |
| + 0005 180 towards the room | 38.0 s | 90 % | 0.88 | 24.5 s |
| + 0006 faster turns | 32.9 s | 94 % | 0.89 | 22.9 s |
| + 0007 steadier corridor PID | 27.6 s | 97 % | 0.30 | 23.2 s |
| + learned policy (Python model) | 26.9 s | 97 % | 0.40 | 22.0 s |

The policy's 97 % is worked out from its score, touches and way back, not
read from its batch file (`batch_readme_ai_demon.csv`). In safe the score
went from 45.5 s to 30.1 s with the four fixes and 30.5 s with the policy,
the touches from 1.95 to 0.28 and 0.31.

The GIF (`docs/images/before-after.gif`) sets the firmware and simulator
as pushed before this work (`origin/main` at 38448bd, run in its own
worktree and saved with `experiments.runfile`) against the fixed firmware
with `runs/steady/best_demon.zip`, on `val:1280` in demon:

```
uv run python -m experiments.test_track --maze val:1280 --profiles demon \
    --policy runs/steady/best_demon.zip --label "after: fixed firmware + policy"
uv run python -m experiments.view val:1280 --profile demon --speed 2 --fps 20 --hold 4 \
    --width 1600 --titles "Before" "After fixes and AI training" \
    --compare runs/test_track/pushed_main-val-1280-demon.json.gz \
    "runs/test_track/after_fixed_firmware_+_policy-val-1280-demon.json.gz" \
    --save docs/images/before-after.gif
```

The same with `--theme dark --save docs/images/before-after-dark.gif` makes
the GIF for dark pages; `results_chart` writes `results-dark.png` beside
`results.png`. The README picks its GIF by the reader's theme (`<picture>`).

The network figure (`docs/images/network.png` and `network-dark.png`) draws
the chosen demon policy's own weights:

```
uv run python -m experiments.network_figure runs/steady/best_demon.zip docs/images/network.png
```
