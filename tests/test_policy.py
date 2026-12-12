"""The integer policy Styrmodul would run (firmware/policy/policy.c)."""
import itertools
import math
import os
import random
import re
import shutil
import subprocess
import tempfile
import unittest

from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import sim

try:
    import numpy as np

    from rl import env as rl_env
except ImportError:
    np = None
try:
    import stable_baselines3
except ImportError:
    stable_baselines3 = None

POLICY_C = os.path.join(fw.FIRMWARE_DIR, "policy", "policy.c")
SHAPES = [(fw.POLICY_H1, fw.POLICY_OBS), (fw.POLICY_H1,), (fw.POLICY_H2, fw.POLICY_H1),
          (fw.POLICY_H2,), (fw.POLICY_ACT, fw.POLICY_H2), (fw.POLICY_ACT,)]


def random_net(rng, scale=0.4):
    return [round(rng.gauss(0, scale) * fw.POLICY_ONE) for shape in SHAPES for _ in range(math.prod(shape))]


def float_act(weights, obs):
    """The same network in floating point, from the Q12 weights."""
    vals, i, parts = [w / fw.POLICY_ONE for w in weights], 0, []
    for shape in SHAPES:
        n = math.prod(shape)
        parts.append(vals[i:i + n])
        i += n
    x = [o / fw.POLICY_ONE for o in obs]
    for k, (rows, cols) in enumerate([SHAPES[0], SHAPES[2], SHAPES[4]]):
        w, b = parts[2 * k], parts[2 * k + 1]
        y = [sum(w[r * cols + c] * x[c] for c in range(cols)) + b[r] for r in range(rows)]
        x = [math.tanh(v) for v in y] if k < 2 else [max(-1.0, min(1.0, v)) for v in y]
    return x


class IntegerNetwork(unittest.TestCase):
    def test_size_matches_policy_h(self):
        self.assertEqual(fw.net_size(), sum(math.prod(s) for s in SHAPES))

    def test_tanh_table(self):
        with open(POLICY_C) as f:
            src = f.read()
        body = re.search(r"TANH\[TANH_POINTS\] POLICY_ROM = \{(.*?)\};", src, re.DOTALL).group(1)
        table = [int(v) for v in body.replace("\n", "").split(",") if v.strip()]
        self.assertEqual(table, [round(math.tanh(i / 64) * 4096) for i in range(257)])

    def test_integers_follow_floating_point(self):
        rng = random.Random(1)
        weights = random_net(rng)
        net = fw.net_array(weights)
        worst = 0.0
        for _ in range(200):
            obs = [round(rng.uniform(-2, 2) * fw.POLICY_ONE) for _ in range(fw.POLICY_OBS)]
            got = fw.policy_act(net, obs)
            want = float_act(weights, obs)
            worst = max(worst, *(abs(g / fw.POLICY_ONE - w) for g, w in zip(got, want, strict=True)))
        self.assertLess(worst, 0.005)            # some Q12 steps: under one PWM step (0.009)

    @unittest.skipIf(shutil.which("avr-gcc") is None, "needs avr-gcc")
    def test_compiles_for_styrmodul(self):
        """The weights in flash (PROGMEM) on the ATmega1284P: builds there too."""
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run(["avr-gcc", "-mmcu=atmega1284p", "-Os", "-std=c99", "-Wall", "-Wextra", "-Werror",
                            "-c", POLICY_C, "-o", os.path.join(tmp, "p.o")], check=True)

    def test_wrong_size_refused(self):
        with self.assertRaises(ValueError):
            fw.net_array([0] * 10)

    def test_compiles_for_the_robot_strictly(self):
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic", "-c", POLICY_C,
                            "-o", os.path.join(tmp, "p.o")], check=True)


@unittest.skipIf(np is None, "needs the gym extra")
class SameAsTraining(unittest.TestCase):
    def test_pwm_as_in_python(self):
        one = fw.POLICY_ONE
        grid = [-one, -one + 1, -2049, -2048, -1, 0, 1, 7, 2048, one - 1, one]
        for pid in ((90, 90), (150, 60), (20, 200), (255, 255), (0, 40), (128, 127)):
            for speed in grid:
                for steer in grid:
                    self.assertEqual(fw.policy_pwm(speed, steer, *pid),
                                     rl_env.to_pwm([speed / one, steer / one], *pid), (speed, steer, pid))

    def test_observation(self):
        maze = mz.generate(4, 4, seed=1)
        seen = []
        sim.run(maze, seed=1, profile=fw.PROFILE_DEMON, policy=lambda d: seen.append(d) or None)
        self.assertGreater(len(seen), 100)
        one = fw.POLICY_ONE
        for before, d in itertools.pairwise(seen):
            f = d.features
            self.assertEqual(f[4:7], before.features[0:3])            # the step before
            self.assertEqual(sum(f[11:16]), one)                       # one next move
            self.assertEqual(f[10], one if d.obs.returning else 0)
            self.assertEqual(f[16], one)                               # demon
            self.assertEqual(f[7], max(-2 * one, min(2 * one, round(d.obs.heading_err * one / 900))))
            self.assertTrue(all(-2 * one <= v <= 2 * one for v in f))
        self.assertEqual(seen[0].features[4:7], seen[0].features[0:3])  # first step: before is now

    def test_net_drives_the_corridors(self):
        weights = random_net(random.Random(2), scale=0.2)
        maze = mz.generate(4, 4, seed=3)
        r = sim.run(maze, seed=3, profile=fw.PROFILE_SAFE, trace=True, net=weights)
        used = [f.out for f in r.trace if f.out.policy]
        self.assertGreater(len(used), 50)
        self.assertTrue(all(o.state == 2 for o in used))                # STATE_CORRIDOR_PID
        again = sim.run(maze, seed=3, profile=fw.PROFILE_SAFE, net=weights)
        self.assertEqual((r.outcome, r.time), (again.outcome, again.time))


@unittest.skipIf(stable_baselines3 is None, "needs the rl extra")
class Export(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from stable_baselines3 import PPO

        from rl.train import NET_ARCH
        cls.model = PPO("MlpPolicy", rl_env.MazeEnv(), policy_kwargs={"net_arch": NET_ARCH},
                        seed=0, device="cpu")

    def test_c_runs_as_the_model(self):
        """The exported network drives like the model: same PWM, give or take
        one, on a PID's PWM of 120 both sides."""
        from rl import export
        weights = export.quantise(self.model)
        maze = mz.generate(4, 4, seed=5)
        driver = rl_env.Driver(self.model, fw.PROFILE_DEMON)
        net = fw.net_array(weights)
        diffs = []

        def compare(d):
            mine = driver(d)
            c = fw.policy_act(net, d.features)
            diffs.append(max(abs(a - b) for a, b in zip(fw.policy_pwm(*mine, 120, 120),
                                                          fw.policy_pwm(*c, 120, 120), strict=True)))
            return mine
        sim.run(maze, seed=5, profile=fw.PROFILE_DEMON, policy=compare)
        self.assertGreater(len(diffs), 100)
        self.assertLessEqual(max(diffs), 1)

    def test_c_source_compiles(self):
        from rl import export
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "policy_net.c")
            export.write(self.model, path, source="test")
            subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
                            "-I" + os.path.dirname(POLICY_C), "-c", path, "-o", os.path.join(tmp, "n.o")],
                           check=True)

    def test_refuses_what_overflows(self):
        import torch
        from stable_baselines3 import PPO

        from rl import export
        from rl.train import NET_ARCH
        big = PPO("MlpPolicy", rl_env.MazeEnv(), policy_kwargs={"net_arch": NET_ARCH}, device="cpu")
        with torch.no_grad():
            big.policy.mlp_extractor.policy_net[0].weight.fill_(7.0)
        with self.assertRaises(ValueError):
            export.quantise(big)
        wrong = PPO("MlpPolicy", rl_env.MazeEnv(), device="cpu")   # 64 + 64
        with self.assertRaises(ValueError):
            export.quantise(wrong)


if __name__ == "__main__":
    unittest.main()
