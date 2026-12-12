"""The batch runner."""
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

    def test_no_policy_for_super(self):
        with self.assertRaises(SystemExit):
            batch.main(["--policy", "constant:0,0", "--profiles", "super", "--mazes", "1"])
