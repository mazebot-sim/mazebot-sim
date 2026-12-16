import unittest

from experiments import results_chart


def row(outcome, score, timed, ts, tr):
    return {"outcome": outcome, "score": str(score), "timed": str(timed),
            "touches_search": str(ts), "touches_return": str(tr)}


class TestSummary(unittest.TestCase):
    def test_a_failed_attempt_counts_120_s_and_nothing_else(self):
        s = results_chart.summary([row("finished", 30, 20, 1, 1), row("stuck", 0, 0, 9, 9)])
        self.assertEqual(s, {"score": 75.0, "touches": 2, "finished": 50.0, "wayback": 20.0})


if __name__ == "__main__":
    unittest.main()
