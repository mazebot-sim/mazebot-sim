import unittest

from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import sim

try:
    import numpy as np
    from gymnasium.utils.env_checker import check_env

    from rl import env as rl_env
    HAS_GYM = True
except ImportError:
    HAS_GYM = False


class PolicyInTheLoop(unittest.TestCase):
    """The firmware's side: a policy drives only the corridors."""

    def test_asking_and_answering_none_changes_nothing(self):
        maze = mz.generate(4, 4, seed=1)
        asked = []
        own = sim.run(maze, seed=1, profile=fw.PROFILE_DEMON)
        with_none = sim.run(maze, seed=1, profile=fw.PROFILE_DEMON,
                            policy=lambda d: asked.append(d) or None)
        self.assertGreater(len(asked), 100)
        self.assertEqual((own.outcome, own.score, own.time), (with_none.outcome, with_none.score, with_none.time))

    def test_policy_drives_corridors_only(self):
        maze = mz.generate(4, 4, seed=2)
        r = sim.run(maze, seed=2, profile=fw.PROFILE_SAFE, trace=True, policy=lambda d: (150, 140))
        used = [f.out for f in r.trace if f.out.policy]
        self.assertGreater(len(used), 100)
        for out in used:
            self.assertEqual(out.state, 2)                       # STATE_CORRIDOR_PID
            self.assertEqual(out.motors, (150, fw.DIR_FORWARD, 140, fw.DIR_FORWARD))
        # Turns, nodes and the pick-up stay the firmware's.
        self.assertTrue(any(not f.out.policy and f.out.state != 2 for f in r.trace))

    def test_decisions_see_the_way_back(self):
        maze = mz.generate(4, 4, seed=1)
        seen = []
        sim.run(maze, seed=1, profile=fw.PROFILE_SAFE, policy=lambda d: seen.append(d) or None)
        back = [d for d in seen if d.t_lift is not None]
        self.assertTrue(back)
        self.assertTrue(all(d.obs.returning for d in back))
        self.assertFalse(any(d.obs.returning for d in seen if d.t_lift is None))
        self.assertTrue(all(d.obs.corridor for d in seen))


@unittest.skipUnless(HAS_GYM, "needs the gym extra")
class MazeEnvTest(unittest.TestCase):

    def test_to_pwm_bounds(self):
        self.assertEqual(rl_env.to_pwm([1, 0]), (255, 255))
        self.assertEqual(rl_env.to_pwm([-1, 0]), (rl_env.PWM_FLOOR, rl_env.PWM_FLOOR))
        left, right = rl_env.to_pwm([0, 1])
        self.assertLess(left, right)                             # positive steers left
        for a in ([5, -5], [-3, 3], [0.2, -0.7]):
            for pwm in rl_env.to_pwm(a):
                self.assertTrue(rl_env.PWM_FLOOR <= pwm <= 255)

    def test_gymnasium_checker(self):
        env = rl_env.MazeEnv()
        check_env(env, skip_render_check=True)
        env.close()

    def test_episode_return_is_minus_the_score(self):
        env = rl_env.MazeEnv()
        obs, info = env.reset(options={"maze_seed": 1, "profile": "safe"})
        self.assertEqual(obs.shape, (rl_env.OBS_SIZE,))
        t_first = info["t"]
        total, done = 0.0, False
        while not done:
            obs, reward, done, truncated, info = env.step(np.array([0.5, 0.0]))  # PWM ~200
            total += reward
            self.assertFalse(truncated)
        self.assertEqual(info["outcome"], sim.FINISHED)
        searched = sim.START_AT + info["search_time"] - t_first
        expected = -(info["score"] + rl_env.SEARCH_TIME_WEIGHT * searched)
        self.assertAlmostEqual(total, expected, places=6)
        env.close()

    def test_failure_costs_the_penalty(self):
        env = rl_env.MazeEnv()
        env.reset(options={"maze_seed": 1, "profile": "safe"})
        total, done = 0.0, False
        while not done:
            _, reward, done, _, info = env.step(np.array([-1.0, 1.0]))        # slow, hard left: stuck
            total += reward
        self.assertEqual(info["outcome"], sim.STUCK)
        self.assertLess(total, -rl_env.FAIL_PENALTY)
        # The rest of the 10 minutes is charged too: failing early saves nothing.
        self.assertLess(total, -(rl_env.FAIL_PENALTY + sim.MAX_ATTEMPT - info["time"]))
        env.close()

    def test_driver_runs_as_the_environment_steps(self):
        """A model drives a plain run exactly as it drives an episode."""
        model = rl_env.load("constant:0.5,0.05")
        env = rl_env.MazeEnv()
        obs, _ = env.reset(options={"maze_seed": 1, "profile": "demon"})
        seen, done = [obs], False
        while not done:
            obs, _, done, _, info = env.step(model.predict(obs)[0])
            seen.append(obs)
        env.close()

        class Recording(rl_env.Driver):
            def __call__(self, d):
                got.append(rl_env.observe(d))
                return super().__call__(d)
        got = []
        maze = mz.generate(4, 4, seed=1)
        r = sim.run(maze, seed=1, profile=fw.PROFILE_DEMON, policy=Recording(model, fw.PROFILE_DEMON))
        self.assertEqual((r.outcome, r.score), (info["outcome"], info["score"]))
        self.assertEqual(len(got), len(seen) - 1)               # the last obs is the episode's end
        for a, b in zip(got, seen, strict=False):
            np.testing.assert_array_equal(a, b)


    def test_each_episode_draws_its_size(self):
        env = rl_env.MazeEnv(sizes="4x4-7x9")
        seen = set()
        for seed in range(12):
            _, info = env.reset(seed=seed)
            c, r = info["size"]
            self.assertTrue(4 <= c <= 7 and 4 <= r <= 9)
            seen.add(info["size"])
        self.assertGreater(len(seen), 3)
        _, info = env.reset(options={"maze_seed": 1, "profile": "safe", "cols": 7, "rows": 9})
        self.assertEqual(info["size"], (7, 9))
        env.close()
        fixed = rl_env.MazeEnv()                                  # default: always 4 x 4
        self.assertEqual(fixed.reset(seed=3)[1]["size"], (4, 4))
        fixed.close()

    def test_randomise_draws_a_robot_per_episode(self):
        env = rl_env.MazeEnv(randomise=True)
        robots = []
        for k in range(3):
            env.reset(seed=k)
            robots.append(env.robot)
        env.close()
        self.assertEqual(len(set(robots)), 3)
        again = rl_env.MazeEnv(randomise=True)
        again.reset(seed=0)
        again.close()
        self.assertEqual(again.robot, robots[0])
        plain = rl_env.MazeEnv()
        plain.reset(seed=0)
        plain.close()
        self.assertIs(plain.robot, plain.p)

    def test_same_seed_same_episode(self):
        def episode():
            env = rl_env.MazeEnv()
            env.reset(seed=7)
            rewards, done = [], False
            while not done and len(rewards) < 300:
                _, r, done, _, info = env.step(np.array([0.5, 0.1]))
                rewards.append(r)
            env.close()
            return info["maze_seed"], rewards
        self.assertEqual(episode(), episode())


if __name__ == "__main__":
    unittest.main()
