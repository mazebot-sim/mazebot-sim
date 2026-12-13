"""The robot's motion: two wheel pairs (skid steering) driven by PWM and a
direction per side, as Styrmodul's motor_output_t.

Each side's speed follows its commanded speed with a first-order lag:
accel_tau while driving, coast_tau when the PWM is 0 (the motors coast). The
commanded speed comes from the measured speed line. Rotating on the spot (one
side forward, the other back), the wheels skid, so the turn rate has its own
measured line in PWM (spin_rate_slope, spin_pwm_start) instead of following
from the wheel speeds and track_width_eff; the left side can be made to get
further than the right (rotation_left_gain), the skid asymmetry that made the
robot slide sideways in a half turn. Backing
(both sides backward) scales the speed by reverse_speed_gain, since the speed
line is measured forward only. Driving (not rotating on the spot), the robot
pulls to its right on a curve that grows with speed (pull_curve,
pull_curve_per_speed): the weaker right side, measured forward and backing.
Slowing down while driving, a side loses at most brake_decel_max of speed per
second: the tracks' grip on the floor, not the motor, limits a hard stop
(running the motors backwards at full PWM would otherwise stop the robot at
~1 g). Not while rotating on the spot, whose stop is part of the measured
spin times.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .params import G05, RobotParams

FORWARD, BACKWARD = 1, 0   # DIR_FORWARD, DIR_BACKWARD in styrmodul/logic/drive.h


@dataclass
class RobotState:
    x: float = 0.0          # chassis centre, metres
    y: float = 0.0
    theta: float = 0.0      # heading, radians, counter-clockwise from +x
    v_left: float = 0.0     # side speeds, m/s, forward positive
    v_right: float = 0.0


def pwm_to_speed(pwm: int, p: RobotParams = G05) -> float:
    """Steady speed in m/s for a PWM 0..255, from the measured line."""
    return max(0.0, p.speed_slope * (pwm - p.pwm_start))


def _approach(v, target, tau, dt):
    return target + (v - target) * math.exp(-dt / tau)


def _tau(v, target, pwm, p):
    """A side's lag: coasting with the PWM 0, reverse_tau while driven against
    its own motion (until it stops), else accel_tau."""
    if not pwm:
        return p.coast_tau
    return p.reverse_tau if v * target < 0 else p.accel_tau


def _brake_limit(v, new, a_max, dt):
    """new, but losing at most a_max * dt of speed when slowing down."""
    if v > 0 and new < v:
        return max(new, v - a_max * dt)
    if v < 0 and new > v:
        return min(new, v + a_max * dt)
    return new


def step(state: RobotState, left_pwm: int, left_dir: int, right_pwm: int, right_dir: int,
         dt: float, p: RobotParams = G05) -> RobotState:
    """Advances the robot by dt seconds under one motor command."""
    tl = pwm_to_speed(left_pwm, p) * (1 if left_dir == FORWARD else -1)
    tr = pwm_to_speed(right_pwm, p) * (1 if right_dir == FORWARD else -1)
    if left_dir == BACKWARD and right_dir == BACKWARD:
        tl *= p.reverse_speed_gain
        tr *= p.reverse_speed_gain
    vl = _approach(state.v_left, tl, _tau(state.v_left, tl, left_pwm, p), dt)
    vr = _approach(state.v_right, tr, _tau(state.v_right, tr, right_pwm, p), dt)
    if state.v_left * state.v_right >= 0:   # not while rotating on the spot: that stop is
        vl = _brake_limit(state.v_left, vl, p.brake_decel_max, dt)    # part of the measured spin
        vr = _brake_limit(state.v_right, vr, p.brake_decel_max, dt)

    if vl * vr < 0:          # rotating on the spot
        gl = vl * p.rotation_left_gain                # the skid asymmetry
        u = (vr - gl) / 2                             # each side's speed about the centre
        pwm = abs(u) / p.speed_slope + p.pwm_start    # the PWM that gives that speed
        omega = math.copysign(max(0.0, p.spin_rate_slope * (pwm - p.spin_pwm_start)), u)
        v = (gl + vr) / 2
    else:                    # driving: both sides the same way, or one still
        v = (vl + vr) / 2
        pull = p.pull_curve + p.pull_curve_per_speed * abs(v)   # rad/m, to the right
        omega = (vr - vl) / p.track_width_eff - pull * v

    th = state.theta + omega * dt / 2      # midpoint heading
    return RobotState(
        x=state.x + v * math.cos(th) * dt,
        y=state.y + v * math.sin(th) * dt,
        theta=state.theta + omega * dt,
        v_left=vl,
        v_right=vr,
    )


def outline(state: RobotState, p: RobotParams = G05):
    """The robot as two rectangles in world coordinates, each four corners
    counter-clockwise: the body, then the fork in front of it."""
    c, s = math.cos(state.theta), math.sin(state.theta)

    def rect(x0, x1, half_width):
        return [(state.x + x * c - y * s, state.y + x * s + y * c)
                for x, y in ((x0, -half_width), (x1, -half_width), (x1, half_width), (x0, half_width))]

    return [rect(-p.rear_reach, p.body_front, p.width / 2),
            rect(p.body_front, p.front_reach, p.fork_width / 2)]
