"""The robot's measured parameters.

Every value says where it came from: "measured" with a date, "derived" from
measured values, or "guess" until measured (with the measurement that would
replace it). Lengths in metres, times in seconds, angles in radians unless the
name says otherwise.
"""
import random
from dataclasses import dataclass, fields, replace


@dataclass(frozen=True)
class RobotParams:
    # --- Geometry, from the chassis centre (where the side sensors sit) ---
    # The body is 20 x 20 cm with the wheels inside; the centre is 1 cm behind
    # its middle, so the body runs from 11 cm ahead to 9 cm behind it.
    width: float = 0.20               # measured 2026-11-18 (team), 2026-12-12
    length_with_fork: float = 0.275   # measured 2026-12-12: 20 cm body + 7.5 cm fork
                                      # (26.5 cm on 2026-11-18)
    front_sensor_ahead: float = 0.10  # measured 2026-11-18, 2026-12-12: 1 cm in from the front
    front_reach: float = 0.185        # measured 2026-12-12: fork tip
    body_front: float = 0.11          # measured 2026-12-12: the body's front edge
    fork_width: float = 0.08          # measured 2026-12-12, centred
    rear_reach: float = 0.09          # measured 2026-12-12: the body's rear edge

    # --- Driving: speed = slope * (pwm - pwm_start), measured 2026-11-17 ---
    # PWM 90: 1 m in 3.35 s (0.298 m/s); PWM 255: 2 m in 2.21 s (0.905 m/s).
    speed_slope: float = 0.00368      # m/s per PWM step, derived from the two
    pwm_start: float = 9.0            # derived: the line meets zero speed here
    accel_tau: float = 0.16           # estimate 2026-12-12: slowing from 255 to 90 under
                                      # power cost 160 ms x the speed shed (2026-11-18), the
                                      # lag of a 0.16 s first-order step; B2 not measured
    reverse_tau: float = 0.03         # guess 2026-12-13 (B7): a side driven against its own
                                      # motion, as when the firmware drives on out of a turn
                                      # on the spot: the skidding tracks and the motor both
                                      # brake it. Set so the firmware's turns end straight
                                      # (0.16, as accel_tau, turned 1.5 deg too far and the
                                      # left side swung the robot on); measure B7
    coast_tau: float = 0.10           # estimate 2026-12-12: between the firmware's 70 ms
                                      # (SM_OPENING_ROLLOUT_MS) and 0.16 s; B3 not measured
    brake_decel_max: float = 4.0      # estimate 2026-12-12 (range 3-5): from SM_LINE_TO_REAR_MM 0
                                      # "a little less than half the robot was over the line"
                                      # (course repository, 2026-11-26): ~8.5 cm from the tape
                                      # sensor on the line to the stop at PWM 170, 45 ms lag and
                                      # 3 ticks backwards at 255. Measure: stop past the line
    # Backing (both sides backward): the firmware backs out of the goal's dead
    # end at PWM 110 (safe) and 150 (demon, super demon), and brakes actively
    # by running backwards (PWM 150 at nodes, 255 at the finish line).
    reverse_speed_gain: float = 1.0   # measured 2026-12-12: backing 3 m took the same time
                                      # as forward at PWM 90 and 255; 110 and 150 not measured
    # Pull to the right at equal PWM, forward and backing alike (the weaker
    # right side): a constant curve of pull_curve + pull_curve_per_speed * |v|
    # rad/m. Over 3 m the centre ended 22.5 cm right at PWM 90 and 37.9 cm at
    # 255, the mean of 2 forward and 2 backing runs each (2026-12-12); forward
    # and backing differ by less than the spread between runs (16.5-26 cm at 90).
    pull_curve: float = 0.0331         # derived 2026-12-12: rad/m, the line's value at standstill
    pull_curve_per_speed: float = 0.0569   # derived 2026-12-12: rad/m per m/s; 2.87 deg/m at
                                           # 0.298 m/s (PWM 90), 4.85 deg/m at 0.905 (255)

    # --- Rotating on the spot ---
    track_width_eff: float = 0.30     # guess: turning while driving (both sides the same
                                      # way); measure D1. On the spot uses spin_rate_* below
    # Turn rate on the spot (one side forward, the other back), its own line
    # because the wheels skid: a half turn took 2.7 s at PWM 100 and 0.64 s
    # at PWM 255 (2026-12-12, start and stop included). Fitted so that a
    # simulated half turn from standstill, with accel_tau, takes 2.68 s and
    # 0.68 s; steady 76 and 365 deg/s. No single track_width_eff fits both.
    spin_rate_slope: float = 0.0326   # derived 2026-12-12: rad/s per PWM step
    spin_pwm_start: float = 59.5      # derived 2026-12-12: no turn on the spot below this
    # The left side gets further than the right while skidding: the robot slid
    # ~5 cm to its right in any half turn (floor-cross test 2026-11-19, before
    # the 10 % trim); with the trim 0.2-3 cm (2026-12-12, one run per case).
    # Fitted in milestone 3; 1.0 means no slide.
    rotation_left_gain: float = 1.0

    # --- Sensors ---
    # Five IR sensors (course repository WIRING.md): left, right, front-left
    # and rear are GP2Y0A41SK0F (data sheet 4-30 cm), front-right GP2Y0A02YK0F.
    # Sensormodul's linearisation reports the short one up to ~27 cm and "no
    # wall" beyond; Styrmodul calls a side open above 25 cm (since 2026-12-01).
    ir_short_range: tuple = (0.04, 0.27)   # Sensormodul's table: GP2Y0A41SK0F, 27 cm is
                                           # where its signal stays clear of the noise
    ir_long_range: tuple = (0.20, 1.50)    # data sheet: GP2Y0A02YK0F, front-right
    rear_sensor_behind: float = 0.08  # measured 2026-12-12: the rear IR sensor (fitted
                                      # 2026-11-27, ADC7, telemetry byte 6), 1 cm in from the
                                      # rear edge. Nothing in the firmware decides from it yet
    side_sensor_out: float = 0.07     # measured 2026-12-12: the side sensors' faces, 3 cm in
                                      # from the body's sides, level with the centre
    front_sensors_apart: float = 0.07  # measured 2026-12-12: centre to centre, symmetric
    # All five point straight out (ahead, left, right, back): stated by the
    # team 2026-12-13 (A3); the angles were not measured.
    ir_short_period: float = 0.016    # data sheet GP2Y0A41SK0F: one measurement per ~16 ms
    ir_long_period: float = 0.038     # data sheet GP2Y0A02YK0F: ~38 ms
    # Noise: the output voltage is about k / distance, so a fixed voltage noise
    # gives a distance noise of ir_noise_v * d^2 / k, growing with the square of
    # the distance (0.13 cm at 10 cm, 0.8 cm at 25 cm for the short sensor).
    ir_noise_v: float = 0.015         # guess: ADC and supply noise in volts, before
                                      # Sensormodul's moving average; measure S1
    ir_short_k: float = 0.12          # data sheet GP2Y0A41SK0F: ~3 V at 4 cm, 0.4 V at 30 cm
    ir_long_k: float = 0.55           # data sheet GP2Y0A02YK0F: ~2.5 V at 20 cm, 0.4 V at 150 cm
    sensor_lag: float = 0.15          # estimate set 2026-11-17, never measured on its own
    gyro_drift_dps: float = -2.0 / 60  # measured 2026-11-19: -2 degrees a minute
    gyro_scale: float = 1.0           # estimate: a hand-turned 180 read 184.6 (2026-11-18),
                                      # within reading error, so +-3 %; measure C3
    gyro_noise_deg: float = 0.1       # guess: below what the GUI shows (S2, 2026-11-19)
    # Tape sensor: 11 detectors under the front. A goal or the line is reported
    # when at least 5 detectors see tape (Sensormodul TAPE_GOAL_DETECTORS_MIN),
    # so on the 8 cm finish line the robot must be within about +-3 cm of it.
    tape_detectors: int = 11          # course's Reflexsensormodul
    tape_sensor_width: float = 0.112  # measured 2026-12-12
    tape_sensor_ahead: float = 0.15   # measured 2026-12-12: 4 cm ahead of the body, 24 cm
                                      # ahead of the rear edge

    # --- Raw readings, for the firmware in the loop (mazesim/raw.py) ---
    # IR: the ADC value comes from Sensormodul's own calibration tables
    # (linearise.c), read backwards. Outside the tables:
    ir_short_peak: tuple = (0.03, 640)   # guess: GP2Y0A41SK0F's output peaks near 3 cm
                                         # (data sheet figure); closer, it falls again
    ir_long_peak: tuple = (0.15, 560)    # guess: GP2Y0A02YK0F peaks near 15 cm (data sheet)
    ir_fold_zero: float = 0.5            # guess: at 0 cm the output is this share of the peak
    ir_floor_adc: int = 40               # guess: ~0.2 V with nothing in range
    ir_lost_angle_deg: float = 45.0      # estimate (S1b): a wall more askew than this
                                         # returns too little light, read as nothing
    # Gyro: raw Z rate in steps of 15.625 mdeg/s (Sensormodul angle.h: 320 raw
    # per tenth of a degree and 20 ms tick). The bias Sensormodul measures in
    # its first 2 s is off by the measured drift once the run starts.
    gyro_lsb_dps: float = 0.015625
    gyro_bias_lsb: float = 20.0          # guess: the zero-rate offset is drawn in +-this
    gyro_rate_noise_lsb: float = 2.0     # guess: noise per raw reading
    # Tape: raw readings high over black tape, low over the white floor;
    # Sensormodul's threshold is 450 (tape.h).
    tape_high: int = 800                 # guess
    tape_low: int = 100                  # guess
    tape_noise: int = 30                 # guess

    # --- Firmware timing ---
    tick: float = 0.025               # Styrmodul's 40 Hz step


G05 = RobotParams()


# --- Randomised while training (docs/PLAN.md milestone 4) ---
# A policy trained on one set of values learns those values; the guessed and
# estimated ones may well be off on the robot. Each training attempt draws
# them anew in these ranges, so the policy has to cope with all of them.
# Every range is a guess around the value above, wider where the value is a
# guess; data/README.md lists them. ("scale": a factor on the value above.)
RANDOMISED = {
    # Driving
    "speed_slope":         (0.92, 1.08, "scale"),  # guess: the battery's charge; measured within 3 %
    "accel_tau":           (0.10, 0.20, "set"),    # around the estimate 0.16 (B2 not measured);
                                                   # up to 0.20: the robot is up to speed quickly
    "coast_tau":           (0.06, 0.16, "set"),
    "reverse_tau":         (0.02, 0.06, "set"),    # guess (B7 not measured)    # around the estimate 0.10 (B3 not measured)
    "brake_decel_max":     (3.0, 5.0, "set"),      # the estimate's own range
    ("pull_curve", "pull_curve_per_speed"): (0.6, 1.4, "scale"),  # runs spread 16.5-26 cm at PWM 90
    "spin_rate_slope":     (0.85, 1.15, "scale"),  # guess: the floor's grip
    "track_width_eff":     (0.25, 0.40, "set"),    # guess (D1 not measured)
    # Sensors
    "ir_noise_v":          (0.005, 0.04, "set"),   # guess (S1 not measured)
    "ir_floor_adc":        (20, 80, "set"),        # guess
    "gyro_drift_dps":      (-4.0 / 60, 0.0, "set"),  # one measurement, -2 deg/min
    "gyro_scale":          (0.99, 1.01, "set"),    # derived: the firmware's turns, timed by the
                                                   # gyro, fail in the simulator beyond ~1 % and
                                                   # work on the robot (C3's reading by eye: 3 %)
    "gyro_rate_noise_lsb": (1.0, 4.0, "set"),      # guess
    "tape_high":           (600, 900, "set"),      # guess; the threshold is 450
    "tape_noise":          (15, 60, "set"),        # guess
}


def randomised(rng: random.Random, p: RobotParams = G05) -> RobotParams:
    """p with every RANDOMISED value drawn evenly in its range."""
    ints = {f.name for f in fields(RobotParams) if f.type in (int, "int")}
    changes = {}
    for names, (low, high, how) in RANDOMISED.items():
        draw = rng.uniform(low, high)
        for name in (names if isinstance(names, tuple) else (names,)):
            value = getattr(p, name) * draw if how == "scale" else draw
            changes[name] = round(value) if name in ints else value
    return replace(p, **changes)
