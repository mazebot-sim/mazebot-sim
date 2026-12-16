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

    def test_content_box_leaves_out_the_white_margin(self):
        from PIL import Image
        frames = [Image.new("RGB", (100, 60), "white") for _ in range(3)]
        frames[0].paste((0, 0, 0), (20, 10, 30, 20))
        frames[2].paste((200, 0, 0), (60, 30, 70, 50))
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "a.gif")
            frames[0].save(path, save_all=True, append_images=frames[1:])
            self.assertEqual(view.content_box(path, every=1, pad=2), (18, 8, 72, 52))


    def test_main_with_a_policy(self):
        import matplotlib
        matplotlib.use("Agg")
        try:
            import rl.env  # noqa: F401
        except ImportError:
            self.skipTest("needs the gym extra")
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "run.gif")
            view.main(["test:1", "--size", "4x4", "--measured", "--fps", "5", "--width", "400", "--policy", "constant:0.5,0", "--start", "lift",
                       "--speed", "20", "--save", path])
            self.assertGreater(os.path.getsize(path), 1000)

    def test_titles_and_hold(self):
        import matplotlib
        matplotlib.use("Agg")
        from PIL import Image
        with tempfile.TemporaryDirectory() as d:
            frames = {}
            for hold in (0, 1):
                path = os.path.join(d, f"run{hold}.gif")
                view.main(["test:1", "--size", "4x4", "--measured", "--fps", "5", "--width", "300",
                           "--start", "lift", "--speed", "40", "--hold", str(hold),
                           "--theme", "dark" if hold else "light",
                           "--titles", "Before", "After", "--compare", "firmware", "firmware",
                           "--save", path])
                im = Image.open(path)                 # equal frames are merged into one
                frames[hold] = sum(im.seek(k) or im.info["duration"] for k in range(im.n_frames))
            with self.assertRaises(SystemExit):
                view.main(["test:1", "--titles", "One", "--compare", "firmware", "firmware",
                           "--save", os.path.join(d, "x.gif")])
        self.assertAlmostEqual(frames[1] - frames[0], 1000, delta=50)  # ms

    def test_caption_says_when_the_policy_drives(self):
        r = sim.run(mz.generate(4, 4, seed=1), seed=1, trace=True, policy=lambda d: (120, 120))
        mine = next(f for f in r.trace if f.out.policy)
        theirs = next(f for f in r.trace if not f.out.policy)
        self.assertIn("[policy]", view.caption(mine, r, None))
        self.assertNotIn("[policy]", view.caption(theirs, r, None))

if __name__ == "__main__":
    unittest.main()
