# Measurements

Everything known about the real robot and the track, and what is still to be
measured. `mazesim/params.py` holds the values the simulator uses; this file
says where they come from.

## What we have

| Quantity | Value | Source | In `params.py` |
|---|---|---|---|
| Robot width, length | 20 cm, 26.5 cm with fork | measured 2026-11-18 | `width`, `length_with_fork` |
| Fork reach from the centre | ~16.5 cm | estimate, **measure (A1)** | `front_reach` |
| Front sensor ahead of the centre | 10 cm | measured 2026-11-18 | `front_sensor_ahead` |
| Speed per PWM | 3.68 mm/s × (PWM − 9) | derived from two points measured 2026-11-17: PWM 90, 1 m in 3.35 s; PWM 255, 2 m in 2.21 s (`2026-11-17_speed_flying_start.csv`). Two points only: B1 checks the line | `speed_slope`, `pwm_start` |
| Straight-line pull | slight drift to the right at equal PWM, visible over a few metres | observed 2026-11-19, not measured | none yet |
| Slide when rotating on the spot | ~5 cm to the right per half turn, either direction | tape-cross test 2026-11-19, **before** the 10 % trim (`DRIVE_ROTATE_TRIM_PCT`, in every rotation since); with the trim "much better", not measured. C2 replaces it; the firmware also holds the robot 2 cm left of the middle because of it (`SM_CENTRE_LEFT_CM`) | `rotation_left_gain` (not fitted yet) |
| Backing speed | none | not measured; the firmware backs out of the goal's dead end at PWM 110 (safe) and 150 (demon, super demon) since 2026-12-03 (B6) | `reverse_speed_gain` (guess 1.0) |
| Active braking | backwards at PWM 150 for 2 ticks from 170, 5 from 255 at a node; at PWM 255 for 3–4 ticks past the finish line | firmware guesses (`SM_ACTIVE_BRAKE_PWM`, `SM_FINISH_BRAKE_PWM`), not measured (B7) | none yet |
| Rotation rate | PWM 255 turned too far past 90°, 145 fine, 100 slow; at PWM 100 one 90° left turn reached only ~70° in 2 s (2026-11-13, cause not checked) | observations 2026-11-13 to 11-17, not measured (C1) | `track_width_eff` is a guess; the 2 s observation suggests it may be far off |
| 180 in a dead end | arrived ~20° askew from zigzag, 3-7 cm off centre; the rear wheel hit the right wall rotating left, the fork the right wall rotating right | 2026-11-18 and 11-19, `2026-11-18_dead_end_180.csv` | validation (V1) |
| Sensor lag | ~150 ms | estimate (moving average, Pi forwarding, confirmation ticks), set 2026-11-17, never measured on its own | `sensor_lag`; with Sensormodul's code in the loop it becomes a check, not an input |
| Roll-out | 70 ms (~2 cm at PWM 90) | **guess** in the firmware (`SM_OPENING_ROLLOUT_MS`), not measured | `coast_tau` |
| Braking from PWM 255 to 90 | 160 ms × the speed shed | derived 2026-11-18 from Läge B: 6, 12, 11 cm past at PWM 255 (`2026-11-18_opening_stop_offsets.csv`) | none yet |
| Where a side opening is seen | when the robot's centre is at the opening's near corner | 2026-11-17, robot pushed by hand past an opening, GUI read: the side sensors sit at the chassis centre | sensor positions (A3) |
| Stop position at openings | at PWM 90 with the way ahead open, 6 cm past the middle, three of three (2026-11-19); with a wall ahead spot on | `2026-11-18_opening_stop_offsets.csv`. **Old firmware:** target 200 mm past the corner (170 since 2026-11-25), wall stop 15 cm (16, and 18 on the way back, since 2026-11-30/12-01). Validate against the firmware of the day the data was taken, or measure again (V1) | validation (V1) |
| Side IR range | 4–27 cm, beyond = "no wall" (data sheet 4–30 cm; Sensormodul's table stops at 27). Styrmodul calls a side open above 25 cm (20 until 2026-12-01), so noise between 23 and 29 cm decides false nodes | data sheet and Sensormodul's linearisation | `ir_short_range` |
| Rear IR | GP2Y0A41SK0F like the sides, on ADC7, telemetry byte 6; fitted 2026-11-27; not used by the firmware yet. Position not measured (A3) | course repository `WIRING.md` | `rear_sensor_behind` (guess) |
| Front IR range | two sensors, front-left short range 4–27 cm, front-right long range 20–150 cm. Since 2026-12-01: the short one decides below 15 cm (`FRONT_NEAR_TRUST_CM`, 20 until 2026-11-26), and from 15 to 25 cm while the long one reads 30 cm or less; the long one otherwise | data sheet, Sensormodul's `linearise_front()` | `ir_short_range`, `ir_long_range` |
| Tape sensor | 11 detectors, ~11 cm wide, under the front; goal or line reported at 5 or more detectors on tape, after 1 sweep | track specification 1.0 [2.6]; Sensormodul `TAPE_GOAL_DETECTORS_MIN`. Position not measured (A3) | `tape_detectors`, `tape_sensor_width`, `tape_sensor_ahead` (guess) |
| Gyro drift | −2°/min, steady | one run standing still for 5 min, 2026-11-19 (`2026-11-19_gyro_drift_standstill.csv`) | `gyro_drift_dps` |
| Gyro scale | a hand-turned 180° read 184.6° | one reading by eye, 2026-11-18; within reading error (C3 measures it) | none yet |
| Fork | servo pulse 1000 µs lowered to 2000 µs raised; lifting at full servo speed right after stopping tipped the table, 1 s wait and a 2 s lift did not | firmware `gripper.h`; observed 2026-11-20 | fork model (later) |
| At the goal table | the firmware drives on 5 cm past the T's cross bar (`SM_GOAL_CREEP_MM`, 2026-11-30: the table stands 5 cm past the tape), lifts, then backs out of the dead end to the first node (180 mm into it) and turns there, in every profile since 2026-12-03. Backing 13 cm and turning round at the table (2026-11-20) is no longer used | course repository, Styrmodul | goal manoeuvre (later) |
| Control rate | 40 Hz (25 ms) | Styrmodul firmware | `tick` |
| Corridors | 40 ± 2 cm wide, a tree, 90° turns | track specification 1.0, 2.8–2.10 | `maze.CELL` = 40 cm; random width planned |
| Start/finish line | ~8 cm long, centred across the entrance; the robot must cross within ~±3 cm of the middle to see it | track specification 1.0, 2.6 and figure 1 | `maze.START_LINE_LENGTH` |
| Goal | object 20 cm from the end wall, centred; T cross bar 8 cm wide, ~5 cm before it | track specification 1.0, 3.3–3.6 and figure 2 | `maze.T_BAR_WIDTH`, `T_TO_OBJECT`, `OBJECT_FROM_END` |
| Driving speeds | search at the GUI's speed (PWM 90 or 255); way back at 170 (safe) or 255 (demon, super demon); on the goal T at 35; turns at 100–145 (super demon up to 190); backing at 110 or 150 | course repository, Styrmodul (2026-12-03) | which speeds B1, C1 and V2 cover |

## Still to measure

In order of importance. Note the battery voltage at every measurement: speed
depends on it.

| # | What | How | Feeds |
|---|---|---|---|
| A1 | Fork reach from the centre | Ruler, centre to the fork tip and its outer corners | `front_reach`, collisions |
| A2 | Rear reach from the centre | Ruler, centre to the rearmost point and each wheel's outer corner | `rear_reach`, collisions in turns |
| A3 | **L1** Position and angle of each IR sensor (rear included), and of the 11 tape detectors; distance from the tape sensor to the rearmost point | Ruler from the centre; check the side sensors' set-back in a corridor against the GUI | Sensor rays, tape model, whether `SM_LINE_TO_REAR_MM` (200 mm) puts the whole robot over the line |
| A4 | Weight with and without the object; the object's size | Kitchen scale, ruler | Motion with the object (later) |
| B0 | Reference run, every driving session | PWM 90 over 1 m, 3 times, at the start and end of the session and every 20–30 min | How much the battery changed the speed during a session |
| B1 | **L1** Speed at more PWM values | Time 1 m (2 m from 150 up) at PWM 30, 35, 40, 60, 90, 120, 150, 170, 200, 255, 3 runs each; find the lowest PWM that moves | Is the speed line straight? Real `pwm_start`; the inner side when steering; 35 is the speed on the goal T, 170 the safe way back |
| B2 | **L1** Acceleration from standstill | Film a start at PWM 90 and 255 next to a tape measure, position every 0.1 s | `accel_tau` |
| B3 | Roll-out | Film a stop from PWM 90 and 255, position every 0.05 s | `coast_tau` |
| B4 | **L1** Pull to one side | Drive 3 m from a straight tape line with equal PWM, measure the offset, PWM 90 and 255 | Straight-line asymmetry |
| B5 | Battery effect | B1 at PWM 90 and 255 with a nearly flat battery | How much to randomise speed |
| B6 | Backing | Back 1 m by hand at PWM 110 and 150 (temporary GUI speed), time it, and the sideways offset from a tape line | `reverse_speed_gain`, pull when backing |
| B7 | Active braking | The GUI cannot brake this way, so film autonomous runs from above: a node met on the way back at 170 (safe) and 255 (demon), and the stop past the finish line; distance from where the brake starts (first open reading, or the line) to standstill | Braking model; the firmware's brake ticks |
| C1 | Rotation rate on the spot | Time 3 full turns at PWM 100, 145 and 190 (the speeds the firmware turns at), both directions | `track_width_eff` |
| C2 | Slide in a half turn with the 10 % trim | Tape-cross test again, both directions, with and without the object | `rotation_left_gain` |
| C3 | **L1** Gyro scale | Turn exactly 5 turns by hand on a tape mark, compare with the gyro | Gyro model |
| C4 | Autonomous turn accuracy | Real angle after the turn at Läge C (90°) and Läge A (180°) vs the GUI heading | Turn model, validation |
| D1 | **L1** Turning radius while driving | Drive a full circle left and right by hand (inner side at a third), PWM 90 and 255; measure the diameter and the time per circle | How much a difference between the sides turns the robot; whether the inner side stalls at PWM 30 |
| D2 | **L1** Smallest PWM difference that turns the robot | Temporary Styrmodul build: left at 90 − X, right at 90, X = 5–40; drive 2 m, measure the sideways offset | The firmware's dead band (`PID_STEER_MIN`, a guess); the level 1 policy's steering |
| S1 | **L1** Side IR reading vs distance | Each side sensor (and the rear one) against the track's cardboard from 4 to 34 cm in 2 cm steps; lowest and highest GUI value over ~5 s | Sensor curve and noise; where "no wall" begins, around the 25 cm open-side threshold |
| S1b | **L1** Side IR at an angle | As S1, cardboard turned 0°, 15°, 30°, 45° at 10 and 20 cm | Sensor error when the robot points askew |
| S2 | **L1** Gyro standing still | Heading every 30 s for 5 min, 3 power-ons | Noise; checks the drift |
| S3 | Tape sensor at the goal T and the line | How far onto the T before the robot sees it; at which offsets from the middle the ~8 cm start line is still seen | Tape model; how close to the middle the finish needs |
| T1 | **L1** Track details | Exact corridor width, wall thickness, goal table size and position | Maze geometry |
| V1 | Validation: manoeuvres | Telemetry log plus video from above: Läge A, B, C at PWM 90 and on the way back at 255 | Milestone 3 |
| V2 | **L1** Validation: straight corridor | Video from above of a 2 m corridor at PWM 90, 170 and 255 with today's PID; offset from the middle every 20 cm | The zigzag to reproduce (the way back weaved on straights at 170/255, 2026-12-02); the baseline for level 1 |
| V3 | Validation: whole mazes | Two whole mazes, search and way back, every wall touch noted | Milestone 3 |
| V4 | Validation: the finish line | The way back over the ~8 cm line at 170 and 255; offset from the middle when crossing, whether the run ended, where the rear stopped | The finish model; whether the line is missed |

**L1**: needed for level 1, the learned corridor steering. How to do each one
is in [`PROTOCOL.md`](PROTOCOL.md); empty files to fill in are in
[`templates/`](templates/).

## Files

Name files by date and content, e.g. `2026-11-25_turn360.csv`. Videos are too
large for git: put them in a GitHub Release or a shared folder and link them
here.

| File | Date | What, and how it was measured | Used for |
|---|---|---|---|
| `2026-11-17_speed_flying_start.csv` | 2026-11-17 | Steady speed at PWM 90 and 255, three runs each, stopwatch | `speed_slope`, `pwm_start` |
| `2026-11-18_opening_stop_offsets.csv` | 2026-11-18, 11-19 | Stop position before right turns at Läge B and C, ruler against a tape mark | Validation; firmware's opening constants |
| `2026-11-18_dead_end_180.csv` | 2026-11-18 | Side distances, heading and skew before and after the 180 at Läge A | Validation; turn model |
| `2026-11-19_gyro_drift_standstill.csv` | 2026-11-19 | Heading over 5 min standing still, read off the GUI | `gyro_drift_dps` |
