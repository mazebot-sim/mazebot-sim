"""Whole runs with the real firmware."""
import unittest

from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import sim

STRAIGHT = mz.from_paths([[(0, 0), (0, 1), (0, 2)]])
DEAD_END_FIRST = mz.from_paths([[(1, 0), (1, 1), (2, 1)], [(1, 1), (0, 1), (0, 2), (0, 3)]])


class TestRun(unittest.TestCase):
    def test_demon_fetches_the_object(self):
        r = sim.run(STRAIGHT, seed=1, profile=fw.PROFILE_DEMON, max_attempt=60)
        self.assertEqual(r.outcome, sim.FINISHED)
        self.assertEqual(r.touches, 0)
        self.assertAlmostEqual(r.score, r.timed)
        self.assertAlmostEqual(r.timed, r.time - r.search_time)  # the clock starts at the lift
        self.assertGreater(r.search_time, 3)

    def test_explores_a_dead_end_then_finds_the_goal(self):
        r = sim.run(DEAD_END_FIRST, seed=1, profile=fw.PROFILE_DEMON, max_attempt=120)
        self.assertIsNotNone(r.search_time)
        self.assertNotIn(r.outcome, (sim.MISSED, sim.LOST, sim.TIMEOUT))

    def test_way_back_after_backing_out(self):
        """Backed out of the goal facing it, the robot turns right and must
        turn right again at the next corner (patches/0001): without the patch
        the second opening is blanked, it gets lost and takes the T for the
        finish line."""
        r = sim.run(mz.generate(4, 4, seed=6), seed=6, profile=fw.PROFILE_SAFE)
        self.assertEqual(r.outcome, sim.FINISHED)

    def test_score_counts_every_touch(self):
        r = sim.RunResult(sim.FINISHED, None, 4.0, 10.0, 15.0, 1, 2, 0, 0)
        self.assertEqual(r.touches, 3)

    def test_same_seed_same_run(self):
        a = sim.run(STRAIGHT, seed=3, profile=fw.PROFILE_SUPER_DEMON, max_attempt=60)
        b = sim.run(STRAIGHT, seed=3, profile=fw.PROFILE_SUPER_DEMON, max_attempt=60)
        self.assertEqual((a.outcome, a.time, a.timed), (b.outcome, b.time, b.timed))

    def test_timeout(self):
        r = sim.run(STRAIGHT, seed=1, max_attempt=1.0)
        self.assertEqual(r.outcome, sim.TIMEOUT)
        self.assertIsNone(r.score)

    def test_start_pose_behind_the_line(self):
        s = sim.start_pose(STRAIGHT)
        self.assertLess(s.y + 0.185, 0)                          # fork tip outside the maze


if __name__ == "__main__":
    unittest.main()
