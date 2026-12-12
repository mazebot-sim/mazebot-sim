import csv
import os
import tempfile
import unittest

try:
    import stable_baselines3
except ImportError:
    stable_baselines3 = None


@unittest.skipIf(stable_baselines3 is None, "needs the rl extra")
class TestTrain(unittest.TestCase):
    def test_a_short_training_saves_a_model_the_batch_runs(self):
        from experiments import batch, runfile
        from rl import train
        with tempfile.TemporaryDirectory() as tmp:
            cwd = os.getcwd()
            try:
                os.chdir(tmp)
                train.main(["--steps", "1024", "--envs", "1", "--name", "t", "--save-every", "512"])
            finally:
                os.chdir(cwd)
            out = os.path.join(tmp, "runs", "t")
            self.assertTrue(os.path.exists(os.path.join(out, "model.zip")))
            self.assertTrue(os.listdir(os.path.join(out, "checkpoints")))
            with open(os.path.join(out, "test_track.csv")) as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([r["steps"] for r in rows if r["profile"] == "safe"],
                             ["0", "512", "1024"])                  # before, then each checkpoint
            for profile in ("safe", "demon"):
                saved = os.path.join(tmp, "runs", "test_track", f"t-{profile}.json.gz")
                result, where, label = runfile.load(saved)
                self.assertEqual((where, label), ({"track": "test"}, "t"))
                self.assertTrue(result.trace)
            row = batch.run_one(batch.Job("demon", 2, policy=os.path.join(out, "model.zip")))
            s = batch.sim
            self.assertIn(row["outcome"], (s.FINISHED, s.SHORT, s.STUCK, s.LOST, s.MISSED,
                                           s.DROPPED, s.TIMEOUT))


if __name__ == "__main__":
    unittest.main()
