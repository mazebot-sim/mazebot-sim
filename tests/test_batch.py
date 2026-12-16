"""The batch runner."""
import csv
import os
import tempfile
import unittest

from experiments import batch
from mazesim import mazes

try:
    import gymnasium
except ImportError:
    gymnasium = None
from mazesim import sim

SMALL = {"measured": True, "size": "4x4"}   # quick attempts


class TestBatch(unittest.TestCase):
    def test_run_one_is_repeatable(self):
        job = batch.Job("demon", "test:6", **SMALL)
        self.assertEqual(batch.run_one(job), batch.run_one(job))

    def test_a_set_runs_each_maze_as_its_name_says(self):
        with tempfile.TemporaryDirectory() as d:
            cwd = os.getcwd()
            try:
                os.chdir(d)
                batch.main(["test", "--mazes", "3", "--profiles", "demon", "--workers", "2",
                            "--name", "mixed"])
            finally:
                os.chdir(cwd)
            with open(os.path.join(d, "runs", "batch_mixed.csv")) as f:
                rows = list(csv.DictReader(f))
        self.assertEqual([r["maze"] for r in rows], ["test:1", "test:2", "test:3"])
        self.assertEqual([(int(r["cols"]), int(r["rows"])) for r in rows],
                         [mazes.size_for(s) for s in (1, 2, 3)])

    def test_expand(self):
        self.assertEqual(batch.expand(["test", "track:demo"], 2), ["test:1", "test:2", "track:demo"])
        self.assertEqual(len(batch.expand(["val"])), 400)

    def test_a_bad_maze_fails_before_running(self):
        for bad in ("test:0", "val:5", "nope", "track:nope"):
            with self.assertRaises(SystemExit):
                batch.main([bad])

    def test_summary(self):
        rows = [{"outcome": sim.FINISHED, "score": 10.0, "touches_search": 1, "touches_return": 0},
                {"outcome": sim.FINISHED, "score": 20.0, "touches_search": 0, "touches_return": 1},
                {"outcome": sim.STUCK, "score": None, "touches_search": 2, "touches_return": 0}]
        s = batch.summarise(rows)
        self.assertEqual((s.runs, s.finished, s.mean_score), (3, 2, 15.0))
        self.assertAlmostEqual(s.touches_per_run, 4 / 3)
        self.assertEqual(s.outcomes, {sim.FINISHED: 2, sim.STUCK: 1})

    def test_csv(self):
        row = batch.run_one(batch.Job("safe", "test:6", **SMALL))
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "b.csv")
            batch.save([row], path)
            with open(path, encoding="utf-8") as f:
                self.assertEqual(f.readline().strip(), ",".join(batch.FIELDS))


if __name__ == "__main__":
    unittest.main()


@unittest.skipIf(gymnasium is None, "needs the gym extra")
class TestBatchPolicy(unittest.TestCase):
    def test_a_policy_changes_the_run_and_repeats(self):
        own = batch.run_one(batch.Job("safe", "test:3", **SMALL))
        job = batch.Job("safe", "test:3", policy="constant:0.5,0.0", **SMALL)
        first, again = batch.run_one(job), batch.run_one(job)
        self.assertEqual(first, again)
        self.assertNotEqual((own["time"], own["outcome"]), (first["time"], first["outcome"]))

    def test_run_batch_keeps_the_order(self):
        jobs = [batch.Job("safe", f"test:{s}", **SMALL) for s in (3, 1, 2)]
        rows = batch.run_batch(jobs, workers=2)
        self.assertEqual([r["maze_seed"] for r in rows], [3, 1, 2])
        self.assertEqual(rows[1], batch.run_one(jobs[1]))

    def test_robot_drawn_per_seed_unless_measured(self):
        own = batch.run_one(batch.Job("demon", "test:4", **SMALL))
        job = batch.Job("demon", "test:4", size="4x4")
        drawn = batch.run_one(job)
        self.assertEqual(drawn, batch.run_one(job))
        self.assertNotEqual(own["time"], drawn["time"])

    def test_no_policy_for_super(self):
        with self.assertRaises(SystemExit):
            batch.main(["--policy", "constant:0,0", "--profiles", "super", "--mazes", "1"])

    def test_a_policy_drops_super_by_default(self):
        with tempfile.TemporaryDirectory() as d:
            cwd = os.getcwd()
            try:
                os.chdir(d)
                batch.main(["test:1", "--policy", "constant:0,0", "--size", "4x4", "--name", "p"])
            finally:
                os.chdir(cwd)
            with open(os.path.join(d, "runs", "batch_p.csv")) as f:
                self.assertEqual([r["profile"] for r in csv.DictReader(f)], ["safe", "demon"])
