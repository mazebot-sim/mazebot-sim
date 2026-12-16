import math
import unittest
from dataclasses import replace

from mazesim import robot
from mazesim.params import G05
from mazesim.robot import BACKWARD, FORWARD, RobotState


def run(state, cmd, seconds, p=G05):
    for _ in range(round(seconds / p.tick)):
        state = robot.step(state, *cmd, dt=p.tick, p=p)
    return state


class TestRobot(unittest.TestCase):
    def test_speed_matches_measurements(self):
        # Measured 2026-11-17: 0.298 m/s at PWM 90, 0.905 m/s at PWM 255.
        self.assertAlmostEqual(robot.pwm_to_speed(90), 0.298, places=3)
        self.assertAlmostEqual(robot.pwm_to_speed(255), 0.905, places=3)
        self.assertEqual(robot.pwm_to_speed(5), 0.0)

    def test_straight_at_pwm_90_settles_at_measured_speed(self):
        p = replace(G05, pull_curve=0.0, pull_curve_per_speed=0.0)
        s = run(RobotState(), (90, FORWARD, 90, FORWARD), 2.0, p)
        self.assertAlmostEqual(s.v_left, 0.298, places=2)
        self.assertAlmostEqual(s.y, 0.0, places=9)        # straight along +x without the pull
        self.assertAlmostEqual(s.theta, 0.0, places=9)

    def test_pull_matches_the_measured_offset_over_3_m(self):
        # Measured 2026-12-12, flying start: the centre 22.5 cm right after
        # 3 m at PWM 90 and 37.9 cm at 255 (mean of forward and backing).
        for pwm, offset in ((90, -0.225), (255, -0.379)):
            v = robot.pwm_to_speed(pwm)
            s = RobotState(v_left=v, v_right=v)
            while s.x < 3.0:
                s = robot.step(s, pwm, FORWARD, pwm, FORWARD, 0.005)
            self.assertAlmostEqual(s.y, offset, delta=0.01)

    def test_pull_is_to_the_right_when_backing_too(self):
        v = robot.pwm_to_speed(90)
        s = RobotState(v_left=-v, v_right=-v)
        while s.x > -3.0:
            s = robot.step(s, 90, BACKWARD, 90, BACKWARD, 0.005)
        self.assertAlmostEqual(s.y, -0.225, delta=0.01)   # the robot's right faces -y

    def test_coasts_to_a_stop(self):
        s = run(RobotState(v_left=0.3, v_right=0.3), (0, FORWARD, 0, FORWARD), 1.0)
        self.assertLess(abs(s.v_left), 0.001)
        self.assertLess(s.x, 0.05)                         # a few cm of roll-out

    def test_a_side_driven_against_its_motion_stops_fast(self):
        """Out of a left turn on the spot, both sides forward: the backing
        left side stops within reverse_tau's few steps, then speeds up as
        any side does (accel_tau)."""
        spin = RobotState(v_left=-0.3, v_right=0.3)
        as_accel = replace(G05, reverse_tau=G05.accel_tau)
        s = run(spin, (90, FORWARD, 90, FORWARD), 0.1)
        self.assertGreater(s.v_left, 0.0)
        self.assertLess(run(spin, (90, FORWARD, 90, FORWARD), 0.1, as_accel).v_left, 0.0)  # still backing
        swing = run(spin, (90, FORWARD, 90, FORWARD), 0.5).theta
        self.assertLess(swing, run(spin, (90, FORWARD, 90, FORWARD), 0.5, as_accel).theta)
        ahead = run(RobotState(), (90, FORWARD, 90, FORWARD), 0.1)
        self.assertAlmostEqual(ahead.v_left, run(RobotState(), (90, FORWARD, 90, FORWARD), 0.1,
                                                 replace(G05, reverse_tau=1.0)).v_left)

    def test_backing_uses_the_reverse_gain(self):
        s = run(RobotState(), (150, BACKWARD, 150, BACKWARD), 2.0)
        self.assertAlmostEqual(s.v_left, -robot.pwm_to_speed(150), places=2)
        p = replace(G05, reverse_speed_gain=0.8)
        s = run(RobotState(), (150, BACKWARD, 150, BACKWARD), 2.0, p)
        self.assertAlmostEqual(s.v_left, -0.8 * robot.pwm_to_speed(150), places=2)
        self.assertLess(s.x, 0.0)                          # backed along -x

    def test_reverse_gain_leaves_rotation_alone(self):
        p = replace(G05, reverse_speed_gain=0.5)
        a = run(RobotState(), (100, BACKWARD, 100, FORWARD), 1.0)
        b = run(RobotState(), (100, BACKWARD, 100, FORWARD), 1.0, p)
        self.assertAlmostEqual(a.theta, b.theta, places=9)

    def test_rotation_on_the_spot_stays_put_without_asymmetry(self):
        s = run(RobotState(), (100, BACKWARD, 100, FORWARD), 1.0)
        self.assertGreater(s.theta, 0.5)                   # turned left
        self.assertLess(math.hypot(s.x, s.y), 1e-9)

    def test_half_turn_takes_the_measured_time(self):
        # Measured 2026-12-12 from standstill: 2.7 s at PWM 100, 0.64 s at PWM 255.
        for pwm, measured_s in ((100, 2.7), (255, 0.64)):
            s, t = RobotState(), 0.0
            while s.theta < math.pi:
                s = robot.step(s, pwm, BACKWARD, pwm, FORWARD, G05.tick)
                t += G05.tick
            self.assertAlmostEqual(t, measured_s, delta=0.05)
        s = run(RobotState(), (100, FORWARD, 100, BACKWARD), 2.0)
        self.assertLess(s.theta, -1.0)                     # turned right

    def test_no_rotation_on_the_spot_below_the_start_pwm(self):
        s = run(RobotState(), (45, BACKWARD, 45, FORWARD), 2.0)
        self.assertEqual(s.theta, 0.0)

    def test_rotation_asymmetry_makes_it_slide(self):
        p = replace(G05, rotation_left_gain=1.2)
        s = run(RobotState(), (100, BACKWARD, 100, FORWARD), 1.0, p)
        self.assertGreater(math.hypot(s.x, s.y), 0.005)


    def test_braking_limited_by_grip(self):
        """Full PWM backwards from PWM 170 slows at brake_decel_max, not ~1 g."""
        v0 = robot.pwm_to_speed(170, G05)
        s = robot.RobotState(v_left=v0, v_right=v0)
        s = robot.step(s, 255, robot.BACKWARD, 255, robot.BACKWARD, dt=0.025, p=G05)
        self.assertAlmostEqual(v0 - s.v_left, G05.brake_decel_max * 0.025, places=6)

    def test_speeding_up_is_not_limited(self):
        s = robot.step(robot.RobotState(), 255, robot.FORWARD, 255, robot.FORWARD, dt=0.025, p=G05)
        self.assertGreater(s.v_left, G05.brake_decel_max * 0.025)


if __name__ == "__main__":
    unittest.main()
