"""The replay viewer. The drawing tests need the viz extra."""
import importlib.util
import math
import os
import tempfile
import unittest

from experiments import view
from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import sim
from mazesim.params import G05
from mazesim.raw import RawSensors
from mazesim.robot import RobotState

STRAIGHT = mz.from_paths([[(0, 0), (0, 1), (0, 2)]])
HAS_MPL = importlib.util.find_spec("matplotlib") is not None


def run():
    return sim.run(STRAIGHT, seed=1, profile=fw.PROFILE_DEMON, trace=True, max_attempt=60)


class TestViewHelpers(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = run()

    def test_rays_end_at_walls_within_range(self):
        w = STRAIGHT.cell
        middle = RobotState(w / 2, w * 1.5, math.pi / 2)
        by_name = dict(zip([s.name for s in RawSensors(STRAIGHT).ir],
                           view.rays(RawSensors(STRAIGHT), middle), strict=True))
        (x0, _), (x1, _), seen = by_name["left"]
        self.assertTrue(seen)
        self.assertAlmostEqual(x0 - x1, w / 2 - G05.side_sensor_out, places=6)
        _, _, seen = by_name["rear"]                          # the entrance: 60 cm and more
        self.assertFalse(seen)

    def test_sprite_inside_the_measured_robot(self):
        """The drawing never reaches beyond the outline walls.py collides with."""
        for x0, y0, x1, y1, _, _ in view.robot_sprite(G05):
            self.assertGreaterEqual(x0, -G05.rear_reach - 1e-9)
            self.assertLessEqual(x1, G05.front_reach + 1e-9)
            limit = G05.width / 2 if x1 <= G05.body_front + 1e-9 else G05.tape_sensor_width / 2
            self.assertLessEqual(max(abs(y0), abs(y1)), limit + 1e-9)

    def test_start_at_the_lift(self):
        i = view.first_frame(self.result, "lift")
        self.assertTrue(self.result.trace[i].out.lifted)
        self.assertFalse(self.result.trace[i - 1].out.lifted)
        i = view.first_frame(self.result, "0")                 # Start, after the gyro's 2 s
        self.assertGreaterEqual(self.result.trace[i].t, self.result.start_time)
        self.assertLess(self.result.trace[i - 1].t, self.result.start_time)

    def test_object_rides_on_the_fork(self):
        frame = self.result.trace[-1]
        ox, oy = view.object_at(STRAIGHT, frame, True)
        self.assertLess(math.hypot(ox - frame.state.x, oy - frame.state.y), G05.front_reach)
        self.assertEqual(view.object_at(STRAIGHT, frame, False), STRAIGHT.object_position())

    def test_caption(self):
        text = view.caption(self.result.trace[-1], self.result, self.result.trace[0].t)
        self.assertIn("timed", text)
        self.assertIn("finished", view.outcome_line(self.result))


@unittest.skipUnless(HAS_MPL, "needs the viz extra")
class TestViewer(unittest.TestCase):
    def test_draws_and_saves_a_gif(self):
        import matplotlib
        matplotlib.use("Agg")
        result = run()
        v = view.Viewer(STRAIGHT, result, "test", start=view.first_frame(result, "lift"), speed=8)
        for i in (v.index[0], v.index[-1]):
            v.draw(i)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "run.gif")
            v.save(path)
            self.assertGreater(os.path.getsize(path), 1000)


if __name__ == "__main__":
    unittest.main()
