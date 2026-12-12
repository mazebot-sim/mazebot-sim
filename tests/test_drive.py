"""Milestone 1, done when: a robot can drive a commanded path through a
random maze and the simulator reports when it touches a wall."""
import math
import unittest
import xml.etree.ElementTree as ET

from experiments.drive_path import drive, route, start_pose
from mazesim import maze as mz
from mazesim import plot
from mazesim.params import G05
from mazesim.robot import RobotState, outline
from mazesim.walls import _overlap


class TestDrive(unittest.TestCase):
    def test_drives_to_the_goal_of_random_mazes(self):
        for seed in range(6):
            m = mz.generate(5, 4, seed=seed)
            result = drive(m)
            self.assertTrue(result.reached, f"seed {seed}")
            gx, gy = route(m)[-1]
            self.assertLess(math.hypot(result.end.x - gx, result.end.y - gy), 0.05)
            self.assertEqual(result.touches, len(result.touch_points))

    def test_reports_touches(self):
        # Corridors far too narrow for the robot: it cannot help touching.
        m = mz.generate(4, 3, seed=1, width=0.30)
        result = drive(m)
        self.assertGreater(result.touches, 0)
        self.assertEqual(len(result.touch_points), result.touches)

    def test_starts_wholly_behind_the_line(self):
        m = mz.generate(5, 4, seed=4)
        s = start_pose(m)
        line = m.tape()[0]
        self.assertLess(max(y for poly in outline(s) for _, y in poly), line[1])   # entrance is south
        self.assertAlmostEqual(s.theta, math.pi / 2)
        self.assertFalse(any(_overlap(p, seg) for p in outline(s) for seg in m.wall_segments()))


class TestPlot(unittest.TestCase):
    def test_svg_is_well_formed_and_has_everything(self):
        m = mz.generate(4, 3, seed=2)
        text = plot.svg(m, path=[(0.1, 0.1), (0.3, 0.2)], touches=[(0.2, 0.2)],
                        robots=[RobotState(x=0.2, y=0.2)], title="a <test>")
        root = ET.fromstring(text)
        tags = [el.tag.split("}")[1] for el in root.iter()]
        self.assertEqual(tags.count("line"), len(m.wall_segments()))
        self.assertEqual(tags.count("polyline"), 1)
        self.assertEqual(tags.count("circle"), 1)
        self.assertEqual(tags.count("polygon"), len(m.tape()) + 1 + len(outline(RobotState(), G05)))


if __name__ == "__main__":
    unittest.main()
