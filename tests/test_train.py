import csv
import json
import os
import tempfile
import unittest

try:
    import stable_baselines3
except ImportError:
    stable_baselines3 = None


def in_dir(path, fn):
    cwd = os.getcwd()
    try:
        os.chdir(path)
        return fn()
    finally:
        os.chdir(cwd)


def track_steps(out):
    """The steps of the comparison track's rows in safe (test_track.csv)."""
    with open(os.path.join(out, "test_track.csv")) as f:
        return [r["steps"] for r in csv.DictReader(f) if r["profile"] == "safe"]


@unittest.skipIf(stable_baselines3 is None, "needs the rl extra")
class TestTrain(unittest.TestCase):
    def test_train_resume_and_score(self):
        from stable_baselines3 import PPO

        from experiments import batch, runfile
        from rl import train
        with tempfile.TemporaryDirectory() as tmp:
            out = os.path.join(tmp, "runs", "t")
            in_dir(tmp, lambda: train.main(["--steps", "1024", "--envs", "1", "--name", "t",
                                            "--save-every", "512"]))
            for name in ("model.zip", "vecnormalize.pkl", "policy_net.c", "progress.csv", "config.json"):
                self.assertTrue(os.path.exists(os.path.join(out, name)), name)
            with open(os.path.join(out, "config.json")) as f:
                config = json.load(f)
            self.assertEqual(config["settings"]["steps"], 1024)
            self.assertTrue(config["settings"]["randomise"])
            self.assertEqual(config["settings"]["log_std_init"], train.LOG_STD_INIT)
            self.assertEqual(config["settings"]["sizes"], "4x4-7x9")
            self.assertEqual(config["settings"]["learning_rate"], list(train.LEARNING_RATE))
            self.assertEqual(len(config["sessions"]), 1)
            self.assertIn("commit", config["sessions"][0])
            self.assertIn("finished at 1024", config["sessions"][0]["stopped"])
            self.assertEqual(track_steps(out), ["0", "512", "1024", "final"])  # before, checkpoints, end
            for profile in ("safe", "demon"):
                saved = os.path.join(tmp, "runs", "test_track", f"t-{profile}.json.gz")
                result, where, label = runfile.load(saved)
                self.assertEqual((where, label), ({"track": "test"}, "t"))
                self.assertTrue(result.trace)

            # A second session goes on from where the first ended, with more environments.
            with self.assertRaises(SystemExit):                  # already there
                in_dir(tmp, lambda: train.main(["--resume", "runs/t"]))
            in_dir(tmp, lambda: train.main(["--resume", "runs/t", "--steps", "3072", "--envs", "2"]))
            self.assertEqual(PPO.load(os.path.join(out, "model.zip"), device="cpu").num_timesteps, 3072)
            with open(os.path.join(out, "config.json")) as f:
                config = json.load(f)
            self.assertEqual([s["from_steps"] for s in config["sessions"]], [0, 1024])
            self.assertTrue(os.path.exists(os.path.join(out, "progress.csv")))
            self.assertTrue(os.path.exists(os.path.join(out, "progress_2.csv")))
            # The learning rate falls along one line over both sessions, to 0 at --steps.
            model = PPO.load(os.path.join(out, "model.zip"), device="cpu")
            self.assertEqual(model.lr_schedule(1.0), train.LEARNING_RATE[0])
            self.assertEqual(model.lr_schedule(0.0), train.LEARNING_RATE[1])
            self.assertAlmostEqual(model._current_progress_remaining, 1 - 3072 / 3072, places=2)
            steps = track_steps(out)
            self.assertEqual(steps[-1], "final")
            later = [int(v) for v in steps[4:-1]]                     # the resumed session goes on
            self.assertEqual(later, sorted(later))
            self.assertEqual((later[0], later[-1]), (1024, 3072))
            with self.assertRaises(SystemExit):                  # a new run never overwrites one
                in_dir(tmp, lambda: train.main(["--steps", "1024", "--envs", "1", "--name", "t"]))

            row = batch.run_one(batch.Job("demon", "test:2", size="4x4", policy=os.path.join(out, "model.zip")))
            from experiments import validate
            validate.main([out, "--mazes", "1", "--confirm", "1", "--finalists", "1"])
            with open(os.path.join(out, "validation.csv")) as f:
                names = [line.split(",")[0] for line in f.readlines()[1:]]
            self.assertEqual(names[0], "firmware")
            self.assertIn("model.zip", names)
            self.assertTrue(any(n.startswith("checkpoints") for n in names))
            for name in ("best.zip", "best_policy_net.c", "best_safe.zip", "best_demon_policy_net.c",
                         "validation.md", "validation_runs.csv"):
                self.assertTrue(os.path.exists(os.path.join(out, name)), name)
            before = os.path.getmtime(os.path.join(out, "validation.csv"))
            validate.main([out, "--mazes", "1", "--confirm", "1", "--finalists", "1"])  # nothing rerun
            with open(os.path.join(out, "validation.csv")) as f:
                self.assertEqual([line.split(",")[0] for line in f.readlines()[1:]], names)
            self.assertGreaterEqual(os.path.getmtime(os.path.join(out, "validation.csv")), before)
            from experiments import evaluate
            evaluate.main([os.path.join(out, "model.zip"), "--mazes", "1"])
            with open(os.path.join(out, "evaluation.md")) as f:
                text = f.read()
            self.assertEqual(text.count("| safe |") + text.count("| demon |"), 8)   # 4 sets x 2
            with open(os.path.join(out, "evaluation.csv")) as f:
                self.assertEqual(len(f.readlines()), 1 + 4 * 3 * 2)                   # set x driver x profile
            s = batch.sim
            self.assertIn(row["outcome"], (s.FINISHED, s.SHORT, s.STUCK, s.LOST, s.MISSED,
                                           s.DROPPED, s.TIMEOUT))

    def test_latest_picks_the_newest(self):
        from rl import train
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(SystemExit):
                train.latest(tmp)
            ck = os.path.join(tmp, "checkpoints")
            os.makedirs(ck)
            for steps in (500, 2000, 1000):
                open(os.path.join(ck, f"model_{steps}_steps.zip"), "w").close()
            open(os.path.join(ck, "model_vecnormalize_2000_steps.pkl"), "w").close()
            path, norm, steps = train.latest(tmp)
            self.assertEqual(steps, 2000)
            self.assertTrue(path.endswith("model_2000_steps.zip"))
            self.assertTrue(norm.endswith("model_vecnormalize_2000_steps.pkl"))


if __name__ == "__main__":
    unittest.main()
