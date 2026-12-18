# Firmware

`vendor/` is a copy of the robot's control logic from the course repository
(TSEA29, LiU's GitLab, private), so the simulator can run the real code. Use
of the code is approved (`docs/decisions.md` 2026-11-21).

| | |
|---|---|
| Source commit | `e9daedf` (2026-12-10) |
| Uncommitted changes | yes, comments only: copied from a working copy whose comments were shortened after `e9daedf`. With comments stripped, every file is identical to `e9daedf` (checked 2026-12-12) |
| Copied | 2026-12-12 |

## What is in it

| Folder | From | What |
|---|---|---|
| `vendor/styrmodul/` | `styrmodul/logic` | State machine, PID, drive, gripper, route |
| `vendor/sensormodul/` | `sensormodul/logic` | Linearisation of the IR sensors, filter, debounce, gyro angle, tape |
| `vendor/protocol/` | `protocol/protocol.c`, `.h` | The messages between the boards |

Only the `.c` and `.h` files: not the hardware code, the course Makefiles or
the course's tests. The code builds on a Mac with plain `cc -std=c99` and no
warnings.

## Never edit `vendor/` by hand

Change the code in the course repository, then copy it again:

```
firmware/update.sh /path/to/TSEA29projekt/code
```

The script replaces `vendor/` and prints the source commit and whether the
copied files had uncommitted changes. Write both in the table above, in the
same pull request.

It also wraps every `#define` with a value in `styrmodul` and `sensormodul`
in `#ifndef`, so a build can change a setting without touching the code,
e.g. `-DSM_APPROACH_CM=55u`. The default stays the firmware's own.
`protocol` is left as it is: the message format is not something to tune.

## The library

`sim_api.c` does what the boards' main loops do around the logic
(Sensormodul's 20 ms tick, the Pi's forwarding and Start, Styrmodul's 25 ms
step), with plain integers in and out. `make -C firmware` builds it and the
logic into `build/libmazefw.dylib` (`.so` on Linux); `mazesim/firmware.py`
runs `make` itself the first time it is needed, so a changed C file is
rebuilt automatically. To run the simulator with another setting, give it
to Python, which then builds with it:

```
MAZEFW_DEFS=-DSM_APPROACH_CM=55u uv run python -m experiments.batch
```

Without `MAZEFW_DEFS` the next run builds the firmware's own values again.
(`make DEFS=...` alone only builds: Python's own `make` replaces it.)

## Patches

`patches/*.patch` are fixes we found in the simulator and have not yet
made in the course repository. The Makefile builds from `build/src`, a copy
of `vendor/` with the patches applied in order, so `vendor/` stays an exact
copy. Once a fix is in the course repository, run `update.sh` and delete its
patch.

- `0001-reversed-turn-blanks-other-side.patch` (2026-12-12): after backing
  out of the goal to a node, facing the goal, a 90° turn blanked the side
  turned towards (`SM_TURN_SIDE_BLANK_MM`), but the goal's corridor lies on
  the other side. When the next corner turned the same way, the robot saw
  no opening, got lost and drove back to the goal, taking the T for the
  finish line. In 60 mazes per profile: safe finished 37 -> 57, demon
  35 -> 52, super demon 32 -> 44.
- `0002-finish-line-to-rear.patch` (2026-12-12): `SM_LINE_TO_REAR_MM`
  200 -> 300. The tape sensor is 24 cm ahead of the rear edge and the line
  8 cm wide, so at 200 mm the run ended with the rear still on the line,
  and only roll-out carried it over. With the robot's values drawn
  (`--randomise`), a robot a few per cent slower stopped millimetres short:
  safe finished 80 -> 98 of the 4 x 4 set, and no finished run got slower
  (`docs/reference.md`).
- `0003-policy-drives-no-wall-brake.patch` (2026-12-12): not a fix but
  what Styrmodul needs to run the policy. A flag, `policy_drives`, that
  `sim_api.c` sets while a policy drives a corridor; demon's active wall
  brake is off then. Without it, the policy's speed set the brake off
  again after every brake: the robot shook about 42 cm from the wall until
  the attempt timed out (64 of 100 demon attempts on the mixed-size set,
  2026-12-12). With no correction, demon then finishes 92 of the 4 x 4 set
  (firmware 90) and 88 of the mixed-size set (86).

- `0004-heading-from-walls.patch` (2026-12-16): between two walls,
  `heading_ref` is also set from the walls (`SM_WALL_HEADING_MM` 200,
  `SM_WALL_HEADING_GAIN` 4): over each 20 cm, how far the centre moved
  across the corridor ((right - left) / 2) gives the angle the robot really
  drove at. Following the gyro (`SM_HEADING_FOLLOW_DIV`) could not see the
  gyro's drift: the heading damping keeps the robot pointing along
  `heading_ref`, so gyro minus `heading_ref` stayed at 0.3° while both were
  4° off the corridor. `heading_ref` drifted with the gyro, 6° off after
  90 s and 11° after 150 s, and the robot met its turns askew and off the
  middle. Now it stays within about 2°. Firmware alone on the validation
  mazes (seeds 1000-1199, mixed sizes, values drawn, safe and demon): rank
  score 50.3 -> 39.2 s, finished 86 -> 94 %, touches per finished run
  2.1 -> 1.2. Following the gyro faster made it worse (DIV 64: 51.5 s, 32:
  54.9 s).
- `0005-rotate-180-towards-room.patch` (2026-12-16): the 180 at a dead end
  turns left when the right wall reads `SM_ROTATE_180_SIDE_CM` (3) closer
  than the left. The fork's tip is 18.9 cm from the centre and the corridor
  20 cm each side: rotating right from 1-3 cm right of the middle, 43 % of
  the 180s touched the right wall, from further right 87 %, from the left
  none. On the same set: rank 39.2 -> 37.8 s, touches per finished run
  1.2 -> 0.8.

- `0006-faster-turns.patch` (2026-12-16): turns on the spot at PWM 120
  at least (`SM_TURN_SPEED`, was 100) and at most 170 (`SM_TURN_MAX_SPEED`,
  was 145). The turns took about 9 s of the way back, as long as the
  corridors. Firmware alone on validation seeds 1000-1199: rank score
  37.8 -> 33.3 s, finished 93 -> 96 %. 145 at least was far worse (63 s),
  255 at most no better (37.3 s). On the robot, 255 turned too far before
  the heading came from the walls: try 170 there before trusting it.
- `0007-steadier-corridors.patch` (2026-12-16): Kp no longer grows with the
  speed (`SM_KP_REF_SPEED` 130 -> 0), the heading damping is stronger
  (`SM_HEADING_DAMP_DDEG_PER_STEP` 3 -> 2), and the way back stops for a
  turn at 16 cm as the search does (`SM_RETURN_FRONT_STOP_CM` 18 -> 16).
  Demon's failures were mostly on the way back: at PWM 255 the doubled Kp
  swung the robot up to 16 degrees when a wall came back, into wall ends
  the sensors did not see. Seeds 1000-1199: 33.3 -> 30.5 s. On seeds
  1200-1399, used for none of these choices, 0004 and 0005 alone against
  all of 0004-0007: 35.9 -> 30.5 s, touches per finished run 0.80 -> 0.33,
  stuck 13 -> 5 of 400. A stop closer than 16 cm was worse (14: 43 s): the
  fork's tip, 18.9 cm from the centre, hits the wall ahead in the turn.

## The learned policy

`policy/` is our own code, not the course repository's: the learned policy
for the corridors as Styrmodul would run it (`docs/decisions.md`
2026-12-12). Integers only (Q12), weights in flash on the AVR, plain C99.
`policy_observe()` builds what the policy is shown from Styrmodul's own
state, `policy_act()` runs the network and `policy_pwm()` adds its answer,
a speed and a steering correction, to the PID's PWM: no correction drives
as the firmware does. Training takes its observation from the same code, and
`sim_api.c` (`ctrl_step_net()`) runs the network in the simulator, so the
batch scores the code the robot would run (`experiments/batch.py --policy
... --c`). `rl/export.py` writes a trained model's weights as
`policy_net.c`.

To try it on the robot, in the course repository's Styrmodul:

- add `policy.c`, `policy.h` and a `policy_net.c`;
- keep the rear distance from `MSG_TELEMETRY` in `main.c`, as `pi_forward()`
  here does (`main.c` drops it today);
- where the state machine drives a corridor with the PID, correct the
  PID's PWM with the policy and count the distances with the result, as
  `ctrl_step_policy()` in `sim_api.c` does; switched on by a run profile,
  so the PID stays;
- set `policy_drives` while the policy drives (`patches/0003`), so demon's
  active wall brake does not fight the policy's speed;
- one tick with the policy takes at most 104 000 cycles, 13.0 ms of the
  25 ms step at 8 MHz (1.1 ms without), counted in simavr. The multiply
  loop is AVR assembly in `policy.c`: in C, avr-gcc took 23 ms. On a
  laptop the C loop runs, and the answers are the same integers (2000
  observations checked on both).

All of this is done in the course repository's branch `ai-policy`
(2026-12-17): patches 0001-0007 and the policy in Styrmodul, with the
network from `runs/steady/best_demon.zip`, driving in demon only.
