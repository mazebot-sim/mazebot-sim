import os
import tempfile
import unittest

from experiments import batch, validate


def row(outcome, score, profile="safe", seed=1000):
    return {"profile": profile, "maze_seed": seed, "outcome": outcome, "score": score,
            "touches_search": 1, "touches_return": 0}


def result(name, both, safe, demon):
    return {"policy": name, "rank_score": both, "rank_safe": safe, "rank_demon": demon}


class TestValidate(unittest.TestCase):
    def test_validation_mazes_are_their_own(self):
        s = validate.seeds()
        self.assertEqual((s.start, len(s)), (batch.VALIDATION_SEED_START, batch.VALIDATION_MAZES))
        self.assertTrue(all(j.randomise and j.maze_seed in s for j in validate.jobs("m.zip")))
        self.assertFalse(set(s) & set(range(1, batch.REFERENCE_MAZES + 1)))

    def test_a_failure_counts_fail_score(self):
        rows = [row("finished", 30.0), row("stuck", None)]
        self.assertEqual(validate.rank_score(rows), (30.0 + validate.FAIL_SCORE) / 2)

    def test_rank_per_profile(self):
        rows = [row("finished", 30.0, "safe"), row("finished", 50.0, "demon", 1001), row("stuck", None, "demon")]
        s = validate.summary("m.zip", 250000, rows)
        self.assertEqual((s["rank_safe"], s["rank_demon"]), (30.0, (50.0 + validate.FAIL_SCORE) / 2))
        self.assertAlmostEqual(s["rank_score"], (80.0 + validate.FAIL_SCORE) / 3, places=3)

    def test_finalists_are_the_best_by_each_choice(self):
        results = [result("a", 40, 30, 50), result("b", 41, 35, 47), result("c", 39, 33, 45),
                   result("d", 50, 29, 71)]
        self.assertEqual(validate.finalists(results, 1), ["c", "d"])
        self.assertEqual(validate.finalists(results, 2), ["c", "a", "d", "b"])

    def test_second_round_seeds_follow_the_first(self):
        first = {(j.profile, j.maze_seed) for j in validate.jobs("m.zip", 3)}
        more = validate.jobs("m.zip", 5, skip=first)
        self.assertEqual(sorted({j.maze_seed for j in more}), list(validate.seeds(5))[3:])
        self.assertFalse(set(validate.seeds(100 + validate.CONFIRM_MAZES)) & set(range(1, batch.REFERENCE_MAZES + 1)))
        self.assertLess(validate.seeds(100 + validate.CONFIRM_MAZES).stop, batch.TRAIN_SEED_START)

    def test_runs_are_kept_between_calls(self):
        runs = {"m.zip": {("safe", 1000): row("finished", 30.5), ("demon", 1000): row("stuck", None, "demon")}}
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "validation_runs.csv")
            validate.write_runs(path, runs)
            self.assertEqual(validate.read_runs(path), runs)

    def test_policies_oldest_first(self):
        with tempfile.TemporaryDirectory() as run:
            os.makedirs(os.path.join(run, "checkpoints"))
            for steps in (500000, 250000, 1000000):
                open(os.path.join(run, "checkpoints", f"model_{steps}_steps.zip"), "w").close()
            open(os.path.join(run, "checkpoints", "model_vecnormalize_250000_steps.pkl"), "w").close()
            self.assertEqual([s for _, s in validate.policies(run)], [250000, 500000, 1000000])


if __name__ == "__main__":
    unittest.main()
