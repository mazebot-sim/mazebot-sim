import os
import tempfile
import unittest

from experiments import batch, validate


def row(outcome, score):
    return {"outcome": outcome, "score": score, "touches_search": 1, "touches_return": 0}


class TestValidate(unittest.TestCase):
    def test_validation_mazes_are_their_own(self):
        s = validate.seeds()
        self.assertEqual((s.start, len(s)), (batch.VALIDATION_SEED_START, batch.VALIDATION_MAZES))
        self.assertTrue(all(j.randomise and j.maze_seed in s for j in validate.jobs("m.zip")))
        self.assertFalse(set(s) & set(range(1, batch.REFERENCE_MAZES + 1)))

    def test_a_failure_counts_fail_score(self):
        rows = [row("finished", 30.0), row("stuck", None)]
        self.assertEqual(validate.rank_score(rows), (30.0 + validate.FAIL_SCORE) / 2)

    def test_policies_oldest_first(self):
        with tempfile.TemporaryDirectory() as run:
            os.makedirs(os.path.join(run, "checkpoints"))
            for steps in (500000, 250000, 1000000):
                open(os.path.join(run, "checkpoints", f"model_{steps}_steps.zip"), "w").close()
            open(os.path.join(run, "checkpoints", "model_vecnormalize_250000_steps.pkl"), "w").close()
            self.assertEqual([s for _, s in validate.policies(run)], [250000, 500000, 1000000])


if __name__ == "__main__":
    unittest.main()
