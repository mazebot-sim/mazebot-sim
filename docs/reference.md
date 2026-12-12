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
| safe | 94/100 (94%) | 15.33 | 15.36 | 0.26 | lost 1, short 5 |
| demon | 90/100 (90%) | 19.43 | 17.63 | 1.44 | lost 2, stuck 8 |
| super | 70/100 (70%) | 19.00 | 17.54 | 2.12 | lost 12, short 12, stuck 6 |

Safe scores best: the faster profiles win time on the way back but lose more
to wall touches (5 s each) than they win. Over the finished runs, the way
back took 14.0 s (safe), 12.4 s (demon) and 9.1 s (super), and the touches
cost 1.3 s, 7.1 s and 9.9 s; almost all of the faster profiles' touches
are on the way back. Rerun after any change to the
model or the firmware; the numbers are only comparable within one version.
