import math
import unittest
from dataclasses import replace

from mazesim import maze as mz
from mazesim.params import G05
from mazesim.robot import RobotState
from mazesim.sensors import Sensors, ir_sensors

QUIET = replace(G05, ir_noise_v=0.0, gyro_noise_deg=0.0)   # exact geometry


def corridor(width=0.40):
    """A straight dead end, 3 cells long, entered from the south."""
    return mz.Maze(1, 3, open={(0, 0): {mz.S, mz.N}, (0, 1): {mz.S, mz.N}, (0, 2): {mz.S}},
                   entrance=(0, 0), entrance_dir=mz.S, goal=(0, 2), cell=width)


def middle(y=0.60, theta=math.pi / 2, width=0.40):
    return RobotState(x=width / 2, y=y, theta=theta)       # pointing north by default


class TestSensors(unittest.TestCase):
    def test_positions_from_the_measurements(self):
        s = {i.name: i for i in ir_sensors()}
        self.assertEqual((s["left"].x, s["left"].y), (0.0, 0.07))
        self.assertEqual((s["front_right"].x, s["front_right"].y), (0.10, -0.035))
        self.assertEqual((s["rear"].x, s["rear"].y), (-0.08, 0.0))

    def test_in_the_middle_of_a_corridor(self):
        r = Sensors(corridor(), QUIET, seed=1).read(0.0, middle())
        self.assertAlmostEqual(r.left, 0.13)                # 20 cm to the wall, face 7 cm out
        self.assertAlmostEqual(r.right, 0.13)
        self.assertIsNone(r.front_left)                     # end wall 50 cm ahead: beyond 27 cm
        self.assertAlmostEqual(r.front_right, 0.50)         # the long-range sensor sees it
        self.assertIsNone(r.rear)                           # out through the entrance
        self.assertEqual(r.heading, 0.0)

    def test_range_limits(self):
        sensors = Sensors(corridor(), QUIET, seed=1)
        close = sensors.read(0.0, middle(y=1.20 - 0.12))     # end wall 2 cm from the front faces
        self.assertEqual(close.front_left, 0.04)            # below range: its nearest distance
        self.assertEqual(close.front_right, 0.20)
        wide = Sensors(corridor(0.70), QUIET, seed=1).read(0.0, middle(width=0.70))
        self.assertIsNone(wide.left)                        # 28 cm: no wall
        self.assertIsNone(wide.right)

    def test_askew_reads_further(self):
        straight = Sensors(corridor(), QUIET, seed=1).read(0.0, middle())
        askew = Sensors(corridor(), QUIET, seed=1).read(0.0, middle(theta=math.pi / 2 + 0.3))
        self.assertGreater(askew.right, straight.right)

    def test_noise_grows_with_distance_and_flickers_at_the_range_end(self):
        def spread(width):
            sensors = Sensors(corridor(width), G05, seed=3)
            values = [sensors.measure(sensors.ir[0], middle(width=width)) for _ in range(400)]
            return values

        near = spread(0.24)                                  # 5 cm to the wall
        far = spread(0.50)                                   # 18 cm
        self.assertLess(max(near) - min(near), max(far) - min(far))
        edge = spread(0.67)                                  # 26.5 cm, at the 27 cm limit
        self.assertIn(None, edge)
        self.assertTrue(any(v is not None for v in edge))

    def test_same_seed_same_readings(self):
        a = Sensors(corridor(), G05, seed=7)
        b = Sensors(corridor(), G05, seed=7)
        for i in range(20):
            self.assertEqual(a.read(i * 0.005, middle()), b.read(i * 0.005, middle()))

    def test_readings_lag_behind(self):
        sensors = Sensors(corridor(), QUIET, seed=1)
        t = 0.0
        while t < 0.5:
            r = sensors.read(t, middle(width=0.40))
            t += 0.005
        moved = RobotState(x=0.15, y=0.60, theta=math.pi / 2)  # 5 cm to the left, at once
        r = sensors.read(0.55, moved)
        self.assertAlmostEqual(r.left, 0.13)                # 50 ms later: still the old wall
        for t in (0.6, 0.65, 0.7, 0.75):
            r = sensors.read(t, moved)
        self.assertAlmostEqual(r.left, 0.08)                # 250 ms later: caught up

    def test_gyro_drifts_as_measured(self):
        sensors = Sensors(corridor(), QUIET, seed=1)
        sensors.read(0.0, middle())
        r = sensors.read(60.0, middle(theta=math.pi / 2 + 1.0))
        self.assertAlmostEqual(r.heading, 1.0 + math.radians(-2.0), places=9)


if __name__ == "__main__":
    unittest.main()
