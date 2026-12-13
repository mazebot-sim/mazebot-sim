# Measurements

Everything known about the real robot and the track, and what is still to be
measured. `mazesim/params.py` holds the values the simulator uses; this file
says where they come from.

## What we have

| Quantity | Value | Source | In `params.py` |
|---|---|---|---|
| Robot body | 20 × 20 cm, wheels inside; the centre (between the side sensors) 1 cm behind the body's middle, so the body runs from 11 cm ahead to 9 cm behind it | measured 2026-12-12 (`2026-12-12_A1_A2_A3_geometry.csv`) | `width`, `rear_reach` |
| Fork | 7.5 cm ahead of the body, 8 cm wide, centred: tip 18.5 cm from the centre; 27.5 cm long with the fork (26.5 cm on 2026-11-18) | measured 2026-12-12 | `front_reach`, `body_front`, `fork_width`, `length_with_fork` |
| IR sensors | 1.2 cm wide. Front: 1 cm in from the front (10 cm ahead), 7 cm apart centre to centre. Sides: at the centre, 3 cm in from the body's sides (7 cm from the centre). Rear: in the middle, 1 cm in (8 cm behind). Angles not measured | measured 2026-12-12 | `front_sensor_ahead`, `rear_sensor_behind`, `side_sensor_out`, `front_sensors_apart`; angles assumed straight out |
| Speed per PWM | 3.68 mm/s × (PWM − 9) | derived from two points measured 2026-11-17: PWM 90, 1 m in 3.35 s; PWM 255, 2 m in 2.21 s (`2026-11-17_speed_flying_start.csv`). Checked 2026-12-12 over 3 m: 0.291 and 0.908 m/s along the drifting arc, within 3 % (`2026-12-12_speed_3m.csv`). Two PWM values only: B1 checks the line | `speed_slope`, `pwm_start` |
| Straight-line pull | to the right at equal PWM, forward and backing: over 3 m 24 cm at PWM 90 and 39 cm at 255 forward, 21 and 37 cm backing; a constant curve of 3.1°/m (90) and 4.9°/m (255) forward, 2.6 and 4.7°/m backing. The same direction both ways means the right side is the weaker one, not a sloping floor. Unchecked, the robot reaches a wall of a 40 cm corridor after ~1.9 m (90) and ~1.5 m (255) | measured 2026-12-12, 2 runs per case (`2026-12-12_B4_straight_pull.csv`, `2026-12-12_B6_backing.csv`). In the simulator one curve for both directions, from the mean of all four runs per PWM: 22.5 cm (2.87°/m) at 90, 37.9 cm (4.85°/m) at 255, linear in speed between | `pull_curve`, `pull_curve_per_speed` |
| Slide when rotating on the spot | ~5 cm to the right per half turn, either direction, **before** the 10 % trim (`DRIVE_ROTATE_TRIM_PCT`, in every rotation since); with the trim 3 cm right (turning right) and 1 cm right (left) at PWM 100, under 1 cm at 255 | tape-cross test 2026-11-19; with the trim 2026-12-12, one run per case (`2026-12-12_C1_C2_half_turns.csv`). C2 still needs 5 runs and the object; the firmware also holds the robot 2 cm left of the middle because of it (`SM_CENTRE_LEFT_CM`) | `rotation_left_gain` (not fitted yet) |
| Backing speed | the same as forward: 3 m backing took the same time as forward at PWM 90 and 255 (not written down) | 2026-12-12. The firmware backs at PWM 110 (safe) and 150 (demon, super demon) since 2026-12-03, not measured | `reverse_speed_gain` = 1.0 |
| Active braking | backwards at PWM 150 for 2 ticks from 170, 5 from 255 at a node; at PWM 255 for 3–4 ticks past the finish line | firmware guesses (`SM_ACTIVE_BRAKE_PWM`, `SM_FINISH_BRAKE_PWM`), not measured (B7) | none yet |
| Rotation rate on the spot | half a turn in 2.8 s right, 2.6 s left at PWM 100 (67°/s); 0.65 and 0.63 s at 255 (281°/s); start and stop included. Fitted with the start-up lag: 1.87°/s per PWM above PWM 59.5, steady 76°/s at 100 and 365°/s at 255, so the skid eats the low PWM values; no single track width fits both (0.58 m at 100, 0.37 m at 255) | measured 2026-12-12, one run per case (`2026-12-12_C1_C2_half_turns.csv`), GUI at 90 (manual rotation runs at 100). 145 and 190 estimated | `spin_rate_slope`, `spin_pwm_start` |
| 180 in a dead end | arrived ~20° askew from zigzag, 3-7 cm off centre; the rear wheel hit the right wall rotating left, the fork the right wall rotating right | 2026-11-18 and 11-19, `2026-11-18_dead_end_180.csv` | validation (V1) |
| Sensor lag | ~150 ms | estimate (moving average, Pi forwarding, confirmation ticks), set 2026-11-17, never measured on its own | `sensor_lag`; with Sensormodul's code in the loop it becomes a check, not an input |
| Roll-out | 100 ms: ~3 cm from PWM 90, ~9 cm from 255 | **estimate** 2026-12-12 (B3 below); the firmware guesses 70 ms (`SM_OPENING_ROLLOUT_MS`) | `coast_tau` |
| Braking from PWM 255 to 90 | 160 ms × the speed shed | derived 2026-11-18 from Läge B: 6, 12, 11 cm past at PWM 255 (`2026-11-18_opening_stop_offsets.csv`) | `accel_tau` (B2 below) |
| Where a side opening is seen | when the robot's centre is at the opening's near corner | 2026-11-17, robot pushed by hand past an opening, GUI read: the side sensors sit at the chassis centre | sensor positions (A3) |
| Stop position at openings | at PWM 90 with the way ahead open, 6 cm past the middle, three of three (2026-11-19); with a wall ahead spot on | `2026-11-18_opening_stop_offsets.csv`. **Old firmware:** target 200 mm past the corner (170 since 2026-11-25), wall stop 15 cm (16, and 18 on the way back, since 2026-11-30/12-01). Validate against the firmware of the day the data was taken, or measure again (V1) | validation (V1) |
| Side IR range | 4–27 cm, beyond = "no wall" (data sheet 4–30 cm; Sensormodul's table stops at 27). Styrmodul calls a side open above 25 cm (20 until 2026-12-01), so noise between 23 and 29 cm decides false nodes | data sheet and Sensormodul's linearisation | `ir_short_range` |
| Rear IR | GP2Y0A41SK0F like the sides, on ADC7, telemetry byte 6; fitted 2026-11-27; not used by the firmware yet; 8 cm behind the centre | course repository `WIRING.md`; position measured 2026-12-12 | `rear_sensor_behind` |
| Front IR range | two sensors, front-left short range 4–27 cm, front-right long range 20–150 cm. Since 2026-12-01: the short one decides below 15 cm (`FRONT_NEAR_TRUST_CM`, 20 until 2026-11-26), and from 15 to 25 cm while the long one reads 30 cm or less; the long one otherwise | data sheet, Sensormodul's `linearise_front()` | `ir_short_range`, `ir_long_range` |
| Tape sensor | 11 detectors, 11.2 cm wide, centred 4 cm ahead of the body (15 cm ahead of the centre, 24 cm ahead of the rear edge); goal or line reported at 5 or more detectors on tape, after 1 sweep | measured 2026-12-12; Sensormodul `TAPE_GOAL_DETECTORS_MIN`. The detectors one by one not measured | `tape_detectors`, `tape_sensor_width`, `tape_sensor_ahead` |
| Gyro drift | −2°/min, steady | one run standing still for 5 min, 2026-11-19 (`2026-11-19_gyro_drift_standstill.csv`) | `gyro_drift_dps` |
| Gyro scale | a hand-turned 180° read 184.6° | one reading by eye, 2026-11-18; within reading error (C3 measures it) | `gyro_scale` = 1.0 |
| Fork | servo pulse 1000 µs lowered to 2000 µs raised; lifting at full servo speed right after stopping tipped the table, 1 s wait and a 2 s lift did not | firmware `gripper.h`; observed 2026-11-20 | fork model (later) |
| At the goal table | the firmware drives on 5 cm past the T's cross bar (`SM_GOAL_CREEP_MM`, 2026-11-30: the table stands 5 cm past the tape), lifts, then backs out of the dead end to the first node (180 mm into it) and turns there, in every profile since 2026-12-03. Backing 13 cm and turning round at the table (2026-11-20) is no longer used | course repository, Styrmodul | goal manoeuvre (later) |
| Control rate | 40 Hz (25 ms) | Styrmodul firmware | `tick` |
| Corridors | 40 ± 2 cm wide, a tree, 90° turns | track specification 1.0, 2.8–2.10 | `maze.WIDTH_MIN`, `WIDTH_MAX`: each maze draws its width, uniform in 38–42 cm |
| Start/finish line | ~8 cm long, centred across the entrance; the robot must cross within ~±3 cm of the middle to see it | track specification 1.0, 2.6 and figure 1. Where it lies along the corridor is not given: the simulator puts it inside the entrance at the maze's edge, with the entrance's side walls going on 30 cm outside (`ENTRANCE_STUB`, guess) | `maze.START_LINE_LENGTH` |
| Goal | object's centre 20 cm from the end wall, centred; T cross bar 8 cm wide, 5 cm before the object's near edge. Not given: the object's size (guess 5 cm, the square in figure 2, which is not to scale), the tape's width (guess 19 mm, the usual width of electrical tape [2.5]), the stem's length (guess 8 cm, as in figure 2), the table's size (not modelled) | track specification 1.0, 3.3–3.6 and figure 2 | `maze.T_BAR_WIDTH`, `T_TO_OBJECT`, `OBJECT_FROM_END`, `OBJECT_SIZE`, `TAPE_WIDTH`, `T_STEM_LENGTH` |
| Driving speeds | search at the GUI's speed (PWM 90 or 255); way back at 170 (safe) or 255 (demon, super demon); on the goal T at 35; turns at 100–145 (super demon up to 190); backing at 110 or 150 | course repository, Styrmodul (2026-12-03) | `pwm_to_speed`, `spin_rate_slope` |

What the geometry of 2026-12-12 shows:

- **The corridor puzzle of 2026-11-18 is solved.** The side sensors sit 3 cm
  in from the body's sides, so corridor width = left + right + 14 cm, not
  + 20: the readings at Läge A give about 39 cm, inside 38–42.
- **The fork barely fits when rotating on the spot.** Its corners sweep a
  radius of 18.9 cm about the centre (the body's corners 14.9 cm): 1 cm to
  spare in a 40 cm corridor if centred, none in 38 cm, and the firmware holds
  the robot 2 cm left of the middle (`SM_CENTRE_LEFT_CM`). This fits the fork
  hitting the wall in the 180s of 2026-11-18. If the robot really turns about
  the middle between its wheels instead, the numbers shift by about 1 cm.
- **The robot was probably not all over the finish line when the run ended.**
  The tape sensor is 24 cm ahead of the rear edge, and the firmware stopped
  `SM_LINE_TO_REAR_MM` (200 mm) after seeing the line, leaving the rear about
  4 cm short of it, plus the line's width, before roll-out and braking. The
  simulator now runs 300 mm (`firmware/patches/0002`); the course repository
  still has 200.

## Still to measure

Nothing: since 2026-12-12 every value is measured, derived or estimated
(`docs/decisions.md`). Battery level is not modelled, and nothing is filmed.

## Estimated instead of measured (2026-12-12)

Decided 2026-12-12 (`docs/decisions.md`): these values stand in for the
measurement. Each is marked as an estimate in `mazesim/params.py` or here.

| # | Estimate | How |
|---|---|---|
| B1 | PWM 170: 0.59 m/s (±3 %). PWM 35 (on the goal T): ~0.10 m/s, could be as low as 0.05 | The speed line. Only the speeds the firmware drives at matter: 35, 90, 170, 255 forward; 110 and 150 backing (B6). 170 lies between the two measured points; 35 is an extrapolation close to where the wheels stop, so it is the uncertain one |
| B2 | `accel_tau` 0.16 s | Slowing from PWM 255 to 90 under power cost 160 ms × the speed shed (2026-11-18), which is what a first-order lag of 0.16 s gives; speeding up is taken to be the same |
| B3 | `coast_tau` 0.10 s (range 0.07–0.16): ~3 cm roll-out from PWM 90, ~9 cm from 255 | Between the firmware's 70 ms guess and the 160 ms of slowing under power: coasting, nothing drives the wheels, but the gearboxes brake them less than the motor does |
| S1 | Reading ≈ true distance; noise σ ≈ 0.15 cm at 10 cm, 0.4 cm at 15 cm, 0.8 cm at 25 cm, growing with the distance squared | Data sheet GP2Y0A41SK0F: output ≈ 12 V·cm / distance (3 V at 4 cm, 0.4 V at 30 cm), so a fixed 15 mV of voltage noise is σ = 0.015 × d² / 12 cm. Sensormodul's moving average lowers it, its linearisation adds an unknown ±1 cm |
| S1b | No extra error up to ~40° beyond the geometry: the ray-cast gives distance / cos(angle) by itself (+3 % at 15°, +15 % at 30°); beyond ~45° treat the reading as lost | Triangulating IR sensors are insensitive to the surface angle until little light comes back |
| B7 | `reverse_tau` 0.03 s: a side driven against its own motion (out of a turn on the spot, or into one) | Guess 2026-12-13: set so the firmware's 90° turns end straight, as on the robot, where `SM_TURN_LAG_TICKS` was tuned for that. With `accel_tau` (0.16 s) the left side, still backing when the firmware drove on, swung the robot several degrees past the corridor, and demon met the wall accelerating out of the turn: 5.0 touches per attempt on the mixed validation set, 2.0 with 0.03 s. Measure: the gyro's heading 1 s after five left and five right 90° turns |
| C3 | Gyro scale 1.00 (±3 %) | One hand-turned 180° read 184.6° (2026-11-18), within reading error |
| T1 | Corridors 40 ± 2 cm | Track specification 1.0, as `maze.CELL` and the planned random width |
| S3 | Not needed: the robot sees the line in practice | Observed by the team |
| B4 | Heading change over 3 m: 9° at PWM 90, 15° at 255; spread between runs ±2–4 cm | From the measured offsets as a constant curve; the spread from the two runs per PWM |
| B6 | Backing at PWM 110: 0.37 m/s, pull ~2.9°/m; at 150: 0.52 m/s, ~3.4°/m, both to the right | The speed line with `reverse_speed_gain` 1.0 (backing matched forward at 90 and 255); the pull interpolated between 2.6°/m (90) and 4.7°/m (255) backing |
| C1 | On the spot at PWM 145: 160°/s; at 190: 244°/s, steady | `spin_rate_slope`, `spin_pwm_start`, between and beyond the two measured points |
| C2 | Slide under 3 cm per half turn; the object changes nothing; `rotation_left_gain` stays 1.0 | One run per case 2026-12-12 |
| S2 | Drift −2°/min after every power-on; noise below what the GUI shows | One 5 min run 2026-11-19 |
| Raw | IR: ADC from Sensormodul's tables read backwards; peak at ~3 cm (short) and ~15 cm (long), half the peak at 0 cm, ~0.2 V (ADC 40) with nothing in range; lost beyond 45° askew. Gyro: bias ±20 raw steps (±0.3°/s), noise 2 steps. Tape: 800 over tape, 100 over the floor, noise 30 (threshold 450) | Guesses, from the data sheets' figures and `tape.h`; only matter near their limits (a wall closer than 4 cm, a dirty floor). `ir_short_peak`, `ir_long_peak`, `ir_fold_zero`, `ir_floor_adc`, `ir_lost_angle_deg`, `gyro_*_lsb`, `tape_*` |
| Brake | `brake_decel_max` 4 m/s² (3–5): from PWM 170, ~8.5 cm from the tape sensor on the line to the stop | The team's note at `SM_LINE_TO_REAR_MM` 0 (course repository, 2026-11-26): a little less than half the robot over the line. Measure: where the rear edge stops past the line, safe and demon, 2–3 runs each |
| A3 | Sensor angles: front 0°, sides ±90°, rear 180°; the 11 tape detectors evenly spaced over 11.2 cm, ~1 cm apart | How they are mounted; the IR sensors point straight out (the team, 2026-12-13) |

## Randomised while training (2026-12-12)

Training draws these anew for every attempt, evenly in the range, so a
policy cannot fit the values above that are only estimated or guessed
(`mazesim/params.py RANDOMISED`). The evaluation sets are scored both with
the values as they are and with each seed drawing its own
(`experiments/batch.py --randomise`, `docs/reference.md`). Every range is a
guess around the value above.

| Value | Range | Why this wide |
|---|---|---|
| `speed_slope` | × 0.92–1.08 | measured within 3 %; the battery's charge moves it (not modelled) |
| `accel_tau` | 0.10–0.20 s | B2 estimated, not measured; no slower than 0.20, as the robot is up to speed quickly |
| `coast_tau` | 0.06–0.16 s | B3 estimated, not measured |
| `reverse_tau` | 0.02–0.06 s | B7 guessed; turns end within ~1° of straight across it |
| `brake_decel_max` | 3–5 m/s² | the estimate's own range |
| `pull_curve`, `pull_curve_per_speed` | × 0.6–1.4, one factor | single runs spread 16.5–26 cm at PWM 90 |
| `spin_rate_slope` | × 0.85–1.15 | the floor's grip |
| `track_width_eff` | 0.25–0.40 m | a guess (D1) |
| `ir_noise_v` | 0.005–0.04 V | a guess (S1) |
| `ir_floor_adc` | 20–80 | a guess |
| `gyro_drift_dps` | −4 to 0 °/min | one measurement of −2 |
| `gyro_scale` | 0.99–1.01 | derived: the firmware's turns are timed by the gyro alone and fail in the simulator beyond ~1 % (at 1.02 safe finishes 76 % and demon 75 % of the reference set, at 1.03 61 % and 65 %), yet they work on the robot; C3's one reading by eye, 184.6° for 180°, says 3 % |
| `gyro_rate_noise_lsb` | 1–4 | a guess |
| `tape_high`, `tape_noise` | 600–900, 15–60 | guesses; the threshold is 450 |

Not drawn: `reverse_speed_gain`, `ir_lost_angle_deg` and `tape_low`, which
changed nothing when drawn (2026-12-13: the firmware on the evaluation sets,
one value drawn at a time); the IR sensors' directions, which point straight
out (A3, confirmed by the team 2026-12-13); the measured geometry, the IR sensors' peaks (they only matter
closer than 4 cm), and `sensor_lag` and `gyro_noise_deg`, which only the
sensor model without the firmware uses.

## Dropped (2026-12-12)

| # | Why |
|---|---|
| D1, D2 | The robot turns only on the spot (90° and 180°); `track_width_eff` stays a guess |
| V2, C4, B7, V3 | Not needed for the simulator's purpose now |
| V1, V4 | Nothing is filmed (decided 2026-12-12) |
| A4 | The object is not modelled |
| B0, B5 | The battery is not modelled |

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
| `2026-12-12_A1_A2_A3_geometry.csv` | 2026-12-12 | Body corners, fork, IR sensors and tape sensor from the centre, ruler | `width`, `front_reach`, `rear_reach`, `length_with_fork`, sensor positions |
| `2026-12-12_speed_3m.csv` | 2026-12-12 | 3 m forward at PWM 90 and 255, flying start, one run each | Check of the speed line |
| `2026-12-12_B4_straight_pull.csv` | 2026-12-12 | Offset after 3 m forward from a tape line, equal PWM, 2 runs per PWM | Straight-line pull |
| `2026-12-12_B6_backing.csv` | 2026-12-12 | Offset after 3 m backing at PWM 90 and 255; time the same as forward | `reverse_speed_gain`, pull when backing |
| `2026-12-12_C1_C2_half_turns.csv` | 2026-12-12 | Time and sideways slide of a half turn on the spot at PWM 100 and 255, with the trim | `spin_rate_slope`, `spin_pwm_start`, `rotation_left_gain` |
