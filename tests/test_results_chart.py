import csv
import importlib.util
import os
import tempfile
import unittest

from experiments import results_chart

HAS_MPL = importlib.util.find_spec("matplotlib") is not None


def row(outcome, score, timed, ts, tr):
    return {"outcome": outcome, "score": str(score), "timed": str(timed),
            "touches_search": str(ts), "touches_return": str(tr)}


class TestSummary(unittest.TestCase):
    def test_a_failed_attempt_counts_120_s_and_nothing_else(self):
        s = results_chart.summary([row("finished", 30, 20, 1, 1), row("stuck", 0, 0, 9, 9)])
        self.assertEqual(s, {"score": 75.0, "touches": 2, "finished": 50.0, "wayback": 20.0})


@unittest.skipUnless(HAS_MPL, "needs the viz extra")
class TestChart(unittest.TestCase):
    def test_writes_a_light_and_a_dark_image(self):
        with tempfile.TemporaryDirectory() as d:
            for _, names in results_chart.STEPS:
                for n in names:
                    with open(os.path.join(d, f"batch_{n}.csv"), "w", newline="") as f:
                        w = csv.DictWriter(f, ["outcome", "score", "timed", "touches_search",
                                               "touches_return"])
                        w.writeheader()
                        w.writerow(row("finished", 30, 20, 1, 0))
            out = os.path.join(d, "r.png")
            results_chart.main([out, "--runs", d])
            self.assertTrue(os.path.exists(out) and os.path.exists(os.path.join(d, "r-dark.png")))


if __name__ == "__main__":
    unittest.main()
