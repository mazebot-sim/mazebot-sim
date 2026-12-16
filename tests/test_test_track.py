"""The comparison track, saved runs and comparing them in the viewer."""
import importlib.util
import os
import tempfile
import unittest

from experiments import runfile, test_track
from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import sim, tracks

HAS_MPL = importlib.util.find_spec("matplotlib") is not None


class TestTrack(unittest.TestCase):
    def test_follows_the_track_rules(self):
        m = tracks.track("test")
        self.assertEqual(mz.check_rules(m), [])
        self.assertEqual((m.cols, m.rows, m.entrance, m.goal), (7, 9, (1, 0), (6, 8)))
        self.assertEqual(sum(m.degree(c) == 4 for c in m.open), 1)     # the crossing at 7

    def test_unknown_track(self):
        with self.assertRaises(KeyError):
            tracks.track("nope")

    def test_labels(self):
        self.assertEqual(test_track.label_for(None), "firmware")
        self.assertEqual(test_track.label_for("runs/ppo1/model.zip"), "ppo1")
        self.assertEqual(test_track.label_for("runs/ppo1/checkpoints/model_500_steps.zip"),
                         "model_500_steps")
        self.assertEqual(test_track.label_for("constant:0.5,0"), "constant-0.5_0")


class TestRunFile(unittest.TestCase):
    def test_a_saved_run_reads_back_the_same(self):
        maze = mz.from_paths([[(0, 0), (0, 1), (0, 2)]])
        r = sim.run(maze, seed=1, profile=fw.PROFILE_DEMON, trace=True, max_attempt=60)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "sub", "run.json.gz")
            runfile.save(path, r, {"seed": 3, "cols": 4, "rows": 4}, "firmware")
            back, where, label = runfile.load(path)
        self.assertEqual((where, label), ({"seed": 3, "cols": 4, "rows": 4}, "firmware"))
        self.assertEqual(back.trace, r.trace)
        self.assertEqual(back.touch_points, [tuple(p) for p in r.touch_points])
        self.assertEqual((back.outcome, back.score, back.time, back.profile),
                         (r.outcome, r.score, r.time, r.profile))
        self.assertEqual(runfile.maze_for(where).open, mz.generate(4, 4, seed=3).open)

    def test_another_maze_by_name(self):
        from mazesim import mazes
        with tempfile.TemporaryDirectory() as d:
            test_track.main(["--maze", "test:5", "--profiles", "demon", "--label", "fw x", "--out", d])
            back, where, label = runfile.load(os.path.join(d, "fw_x-test-5-demon.json.gz"))
        self.assertEqual((where, label), ({"maze": "test:5"}, "fw x"))
        self.assertEqual(runfile.maze_for(where).open, mazes.get("test:5").maze.open)
        self.assertEqual(back.score, test_track.run("demon", maze="test:5", trace=False).score)


@unittest.skipUnless(HAS_MPL, "needs the viz extra")
class TestCompare(unittest.TestCase):
    def test_saved_runs_side_by_side(self):
        import matplotlib
        matplotlib.use("Agg")
        from experiments import view
        with tempfile.TemporaryDirectory() as d:
            test_track.main(["--profiles", "demon", "--out", d])
            saved = os.path.join(d, "firmware-demon.json.gz")
            gif = os.path.join(d, "cmp.gif")
            view.main(["track:test", "--profile", "demon", "--start", "lift", "--speed", "40",
                       "--compare", saved, "firmware", "--save", gif])
            self.assertGreater(os.path.getsize(gif), 1000)

    def test_panels_share_one_clock(self):
        import matplotlib
        matplotlib.use("Agg")
        from experiments import view
        m = tracks.track("test")
        a = test_track.run("demon")
        b = test_track.run("safe")
        v = view.Viewer(m, [a, b], ["a", "b"], [view.first_frame(a, "lift"),
                                                view.first_frame(b, "lift")], speed=10)
        for pn in v.panels:                                   # every run is shown to its end
            self.assertEqual(pn.frame_at(v.index[-1], v.stride), len(pn.frames) - 1)
        v.draw(v.index[0])
        v.draw(v.index[-1])
        lift_a, lift_b = (pn.frames[pn.frame_at(0, v.stride)].t for pn in v.panels)
        self.assertEqual(lift_a, a.trace[view.first_frame(a, "lift")].t)
        self.assertEqual(lift_b, b.trace[view.first_frame(b, "lift")].t)


if __name__ == "__main__":
    unittest.main()
