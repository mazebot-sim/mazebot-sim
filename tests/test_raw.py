"""Raw readings for the firmware in the loop."""
import math
import random
import unittest

from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim.params import G05
from mazesim.raw import LONG_TABLE, SHORT_TABLE, RawSensors, ir_adc_mean
from mazesim.robot import RobotState
from mazesim.sensors import LONG, SHORT


class TestIrAdc(unittest.TestCase):
    def test_tables_read_from_the_firmware(self):
        self.assertEqual(SHORT_TABLE[0], (4, 624))
        self.assertEqual(LONG_TABLE[-1], (150, 88))

    def test_sensormodul_reads_back_the_distance(self):
        for cm in (5, 8, 12, 17, 24):
            adc = round(ir_adc_mean(SHORT, cm / 100))
            self.assertAlmostEqual(fw.linearise(fw.LEFT, adc), cm, delta=1)
        for cm in (25, 45, 90, 140):
            adc = round(ir_adc_mean(LONG, cm / 100))
            self.assertAlmostEqual(fw.linearise(fw.FRONT_RIGHT, adc), cm, delta=cm * 0.05 + 1)

    def test_nothing_in_range(self):
        self.assertEqual(fw.linearise(fw.LEFT, round(ir_adc_mean(SHORT, None))), fw.DIST_NONE)
        self.assertEqual(fw.linearise(fw.LEFT, round(ir_adc_mean(SHORT, 0.40))), fw.DIST_NONE)

    def test_too_close_folds_back(self):
        """Closer than the peak the output falls: a wall at 1 cm reads farther."""
        self.assertLess(ir_adc_mean(SHORT, 0.01), ir_adc_mean(SHORT, 0.03))
        self.assertGreater(fw.linearise(fw.LEFT, round(ir_adc_mean(SHORT, 0.01))), 4)


class TestRawSensors(unittest.TestCase):
    def setUp(self):
        self.maze = mz.from_paths([[(0, 0), (0, 1), (0, 2)]])
        self.sensors = RawSensors(self.maze, G05, random.Random(1))
        w = self.maze.cell
        self.middle = RobotState(w / 2, w * 1.5, math.pi / 2)

    def test_side_walls(self):
        left = next(s for s in self.sensors.ir if s.name == "left")
        expected = self.maze.cell / 2 - G05.side_sensor_out
        self.assertAlmostEqual(self.sensors.distance(left, self.middle), expected, places=6)

    def test_askew_wall_is_lost(self):
        left = next(s for s in self.sensors.ir if s.name == "left")
        askew = RobotState(self.middle.x, self.middle.y, math.pi / 2 + math.radians(50))
        self.assertIsNone(self.sensors.distance(left, askew))

    def test_tape_over_the_goal_bar(self):
        x0, y0, x1, y1 = self.maze.tape()[1]                     # the T's cross bar
        on_bar = RobotState((x0 + x1) / 2, (y0 + y1) / 2 - G05.tape_sensor_ahead, math.pi / 2)
        _, _, tape = self.sensors.read(0.0, on_bar)
        self.assertGreaterEqual(sum(v >= 450 for v in tape), 5)
        _, _, tape = self.sensors.read(0.02, self.middle)
        self.assertEqual(sum(v >= 450 for v in tape), 0)

    def test_gyro_bias_is_calibrated_out(self):
        f = fw.Firmware()
        t, still = 0.0, self.middle
        for _ in range(150):                                     # 3 s standing still
            f.sens_step((0,) * 5, self.sensors.read(t, still)[1])
            t += 0.02
        drift_3s = f.telemetry().heading_ddeg
        self.assertLess(abs(drift_3s), 5)                        # under half a degree


if __name__ == "__main__":
    unittest.main()
