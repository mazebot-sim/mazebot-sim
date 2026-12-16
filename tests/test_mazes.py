"""Maze names: one attempt per name, the same in every tool."""
import unittest

from mazesim import maze as mz
from mazesim import mazes, tracks
from mazesim.params import G05


class TestMazes(unittest.TestCase):
    def test_a_name_is_one_attempt(self):
        a, b = mazes.get("val:1050"), mazes.get("val:1050")
        self.assertEqual((a.seed, a.robot, a.maze.open), (b.seed, b.robot, b.maze.open))
        self.assertEqual((a.maze.cols, a.maze.rows), mazes.size_for(1050))
        self.assertEqual(a.robot, mazes.robot_for(1050))
        self.assertNotEqual(mazes.get("val:1051").robot, a.robot)

    def test_measured_and_fixed_size(self):
        a = mazes.get("test:7", measured=True, size="4x4")
        self.assertEqual((a.maze.cols, a.maze.rows, a.robot), (4, 4, G05))
        self.assertEqual(a.maze.open, mz.generate(4, 4, seed=7).open)

    def test_tracks(self):
        for name in tracks.TRACKS:
            a = mazes.get(f"track:{name}")
            self.assertEqual((a.seed, a.robot), (mazes.TRACK_SEED, G05))
            self.assertEqual(mz.check_rules(a.maze), [])
        demo = mazes.get("track:demo").maze
        self.assertEqual((demo.cols, demo.rows), (7, 9))
        self.assertEqual(mz.distances(demo, demo.entrance)[demo.goal], 45)   # 46 cells

    def test_sizes(self):
        self.assertEqual(mazes.parse_sizes("4x4-7x9"), (4, 4, 7, 9))
        self.assertEqual(mazes.parse_sizes("5x6"), (5, 6, 5, 6))
        for bad in ("7x9-4x4", "1x4-3x4", "4"):
            with self.assertRaises(ValueError):
                mazes.parse_sizes(bad)
        drawn = [mazes.size_for(s) for s in mazes.seeds("test")]
        self.assertTrue(all(4 <= c <= 7 and 4 <= r <= 9 for c, r in drawn))
        self.assertGreater(len(set(drawn)), 10)                   # really mixed

    def test_sets_never_meet(self):
        test, val = set(mazes.seeds("test")), set(mazes.seeds("val"))
        self.assertEqual((len(test), len(val)), (100, 400))
        self.assertFalse(test & val)
        self.assertGreater(mazes.TRAIN_SEED_START, max(test | val))
        self.assertEqual(mazes.names("test", 2), ["test:1", "test:2"])

    def test_bad_names(self):
        for bad in ("test:0", "test:101", "val:999", "val:x", "92", "train:5"):
            with self.assertRaises(ValueError):
                mazes.get(bad)
        with self.assertRaises(KeyError):
            mazes.get("track:nope")


if __name__ == "__main__":
    unittest.main()
