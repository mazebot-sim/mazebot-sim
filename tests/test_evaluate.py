import unittest

from experiments import evaluate


def row(seed, outcome, score, profile="safe"):
    return {"profile": profile, "maze_seed": seed, "outcome": outcome, "score": score,
            "touches_search": 0, "touches_return": 0}


class TestEvaluate(unittest.TestCase):
    def test_every_set_driver_profile_and_maze(self):
        planned = evaluate.jobs("m.zip", 3)
        self.assertEqual(len(planned), 4 * 3 * 2 * 3)
        c = [j for _, d, j in planned if d == "policy (C)"]
        self.assertTrue(all(j.c and j.policy == "m.zip" for j in c))
        self.assertTrue(all(j.policy is None for _, d, j in planned if d == "firmware"))
        drawn = {s for s, _, j in planned if not j.measured}
        self.assertEqual(drawn, {"4x4, values drawn", "mixed, values drawn"})
        self.assertEqual({j.maze for _, _, j in planned}, {"test:1", "test:2", "test:3"})

    def test_paired_counts_only_mazes_both_finished(self):
        firmware = [row(1, "finished", 20.0), row(2, "finished", 30.0), row(3, "stuck", None)]
        policy = [row(1, "finished", 18.0), row(2, "stuck", None), row(3, "finished", 50.0)]
        self.assertEqual(evaluate._paired(firmware, policy), "20.00 -> 18.00 s (1)")
        self.assertEqual(evaluate._paired(firmware, [row(1, "stuck", None)]), "-")


if __name__ == "__main__":
    unittest.main()
