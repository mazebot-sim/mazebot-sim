"""The robot's measured parameters.

Every value says where it came from: "measured" with a date, "derived" from
measured values, or "guess" until measured (with the measurement that would
replace it). Lengths in metres, times in seconds, angles in radians unless the
name says otherwise.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class RobotParams:
    # --- Geometry, from the chassis centre (where the side sensors sit) ---
    width: float = 0.20               # measured 2026-11-18 (team)
    length_with_fork: float = 0.265   # measured 2026-11-18, rear to fork tip
    front_sensor_ahead: float = 0.10  # measured 2026-11-18
    front_reach: float = 0.165        # derived: 0.265 - rear reach; guess until A1
    rear_reach: float = 0.10          # guess: measure A2. Matters since 2026-12-03: the
                                      # robot backs out of the goal's dead end in every profile

    # --- Driving: speed = slope * (pwm - pwm_start), measured 2026-11-17 ---
    # PWM 90: 1 m in 3.35 s (0.298 m/s); PWM 255: 2 m in 2.21 s (0.905 m/s).
    speed_slope: float = 0.00368      # m/s per PWM step, derived from the two
    pwm_start: float = 9.0            # derived: the line meets zero speed here
    accel_tau: float = 0.15           # guess: measure B2 (start from standstill)
    coast_tau: float = 0.07           # guess: the firmware's own guess, ~2 cm roll-out at
                                      # 0.3 m/s (SM_OPENING_ROLLOUT_MS); measure B3
    # Backing (both sides backward): the firmware backs out of the goal's dead
    # end at PWM 110 (safe) and 150 (demon, super demon), and brakes actively
    # by running backwards (PWM 150 at nodes, 255 at the finish line).
    reverse_speed_gain: float = 1.0   # guess: backward speed / forward speed at the same
                                      # PWM; 1.0 assumes the forward line; measure B6

    # --- Rotating on the spot ---
    track_width_eff: float = 0.30     # guess: skid steering turns slower than the wheel
                                      # base suggests; measure C1 (time for 360 degrees)
    # The left side gets further than the right while skidding: the robot slid
    # ~5 cm to its right in any half turn (floor-cross test 2026-11-19, before
    # the 10 % trim). Fitted in milestone 3; 1.0 means no slide.
    rotation_left_gain: float = 1.0

    # --- Sensors ---
    # Five IR sensors (course repository WIRING.md): left, right, front-left
    # and rear are GP2Y0A41SK0F (data sheet 4-30 cm), front-right GP2Y0A02YK0F.
    # Sensormodul's linearisation reports the short one up to ~27 cm and "no
    # wall" beyond; Styrmodul calls a side open above 25 cm (since 2026-12-01).
    ir_short_range: tuple = (0.04, 0.27)   # Sensormodul's table: GP2Y0A41SK0F, 27 cm is
                                           # where its signal stays clear of the noise
    ir_long_range: tuple = (0.20, 1.50)    # data sheet: GP2Y0A02YK0F, front-right
    rear_sensor_behind: float = 0.10  # guess: the rear IR sensor (fitted 2026-11-27, ADC7,
                                      # telemetry byte 6) at the rear edge; measure A3.
                                      # Nothing in the firmware decides from it yet
    sensor_lag: float = 0.15          # estimate set 2026-11-17, never measured on its own
    gyro_drift_dps: float = -2.0 / 60  # measured 2026-11-19: -2 degrees a minute
    # Tape sensor: 11 detectors under the front. A goal or the line is reported
    # when at least 5 detectors see tape (Sensormodul TAPE_GOAL_DETECTORS_MIN),
    # so on the 8 cm finish line the robot must be within about +-3 cm of it.
    tape_detectors: int = 11          # course's Reflexsensormodul
    tape_sensor_width: float = 0.11   # track specification 1.0 [2.6]: "about 11 cm"; measure A3
    tape_sensor_ahead: float = 0.10   # guess: under the front; measure A3. The firmware's
                                      # SM_LINE_TO_REAR_MM (200 mm) assumes it

    # --- Firmware timing ---
    tick: float = 0.025               # Styrmodul's 40 Hz step


G05 = RobotParams()
