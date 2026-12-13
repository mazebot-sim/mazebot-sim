"""The batch runner."""
import csv
import os
import tempfile
import unittest

from experiments import batch

try:
    import gymnasium
except ImportError:
    gymnasium = None
from mazesim import sim


class TestBatch(unittest.TestCase):
    def test_run_one_is_repeatable(self):
        job = batch.Job("demon", 6)
        self.assertEqual(batch.run_one(job), batch.run_one(job))

    def test_sizes(self):
        self.assertEqual(batch.parse_sizes("4x4-7x9"), (4, 4, 7, 9))
        for bad in ("7x9-4x4", "4x4", "1x4-3x4"):
            with self.assertRaises(ValueError):
                batch.parse_sizes(bad)
        sizes = batch.parse_sizes(batch.MIXED_SIZES)
        drawn = [batch.size_for(seed, sizes) for seed in range(1, 101)]
        self.assertEqual(drawn, [batch.size_for(seed, sizes) for seed in range(1, 101)])  # same for all
        self.assertTrue(all(4 <= c <= 7 and 4 <= r <= 9 for c, r in drawn))
        self.assertGreater(len(set(drawn)), 10)                  # really mixed
        self.assertIn((4, 4), drawn)
        self.assertIn((7, 9), set(drawn) | {batch.size_for(s, sizes) for s in range(101, 400)})

    def test_mixed_set_runs_each_seed_at_its_size(self):
        with tempfile.TemporaryDirectory() as d:
            cwd = os.getcwd()
            try:
                os.chdir(d)
                batch.main(["--mazes", "3", "--profiles", "demon", "--sizes", "4x4-7x9",
                            "--workers", "2", "--name", "mixed"])
            finally:
                os.chdir(cwd)
            with open(os.path.join(d, "runs", "batch_mixed.csv")) as f:
                rows = sorted(csv.DictReader(f), key=lambda r: int(r["maze_seed"]))
        sizes = batch.parse_sizes("4x4-7x9")
        self.assertEqual([(int(r["cols"]), int(r["rows"])) for r in rows],
                         [batch.size_for(s, sizes) for s in (1, 2, 3)])

    def test_summary(self):
        rows = [{"outcome": sim.FINISHED, "score": 10.0, "touches_search": 1, "touches_return": 0},
                {"outcome": sim.FINISHED, "score": 20.0, "touches_search": 0, "touches_return": 1},
                {"outcome": sim.STUCK, "score": None, "touches_search": 2, "touches_return": 0}]
        s = batch.summarise(rows)
        self.assertEqual((s.runs, s.finished, s.mean_score), (3, 2, 15.0))
        self.assertAlmostEqual(s.touches_per_run, 4 / 3)
        self.assertEqual(s.outcomes, {sim.FINISHED: 2, sim.STUCK: 1})

    def test_csv(self):
        row = batch.run_one(batch.Job("safe", 6))
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "b.csv")
            batch.save([row], path)
            with open(path, encoding="utf-8") as f:
                self.assertEqual(f.readline().strip(), ",".join(batch.FIELDS))

    def test_evaluation_and_training_mazes_apart(self):
        self.assertGreater(batch.TRAIN_SEED_START, batch.REFERENCE_MAZES)
        # test 1..100, validation 1000..1099 and training 100000.. never meet
        self.assertGreater(batch.VALIDATION_SEED_START, batch.REFERENCE_MAZES)
        self.assertLessEqual(batch.VALIDATION_SEED_START + batch.VALIDATION_MAZES, batch.TRAIN_SEED_START)


if __name__ == "__main__":
    unittest.main()


@unittest.skipIf(gymnasium is None, "needs the gym extra")
class TestBatchPolicy(unittest.TestCase):
    def test_a_policy_changes_the_run_and_repeats(self):
        own = batch.run_one(batch.Job("safe", 3))
        job = batch.Job("safe", 3, policy="constant:0.5,0.0")
        first, again = batch.run_one(job), batch.run_one(job)
        self.assertEqual(first, again)
        self.assertNotEqual((own["time"], own["outcome"]), (first["time"], first["outcome"]))

    def test_run_batch_keeps_the_order(self):
        jobs = [batch.Job("safe", s) for s in (3, 1, 2)]
        rows = batch.run_batch(jobs, workers=2)
        self.assertEqual([r["maze_seed"] for r in rows], [3, 1, 2])
        self.assertEqual(rows[1], batch.run_one(jobs[1]))

    def test_randomised_robot_per_seed(self):
        own = batch.run_one(batch.Job("demon", 4))
        job = batch.Job("demon", 4, randomise=True)
        drawn = batch.run_one(job)
        self.assertEqual(drawn, batch.run_one(job))
        self.assertNotEqual(own["time"], drawn["time"])
        self.assertEqual(batch.robot_for(4), batch.robot_for(4))
        self.assertNotEqual(batch.robot_for(4), batch.robot_for(5))

    def test_no_policy_for_super(self):
        with self.assertRaises(SystemExit):
            batch.main(["--policy", "constant:0,0", "--profiles", "super", "--mazes", "1"])
