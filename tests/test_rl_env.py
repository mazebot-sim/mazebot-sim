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
        faster = fw.POLICY_ONE // 2                              # +64 PWM on both sides
        r = sim.run(maze, seed=2, profile=fw.PROFILE_SAFE, trace=True, policy=lambda d: (faster, 0))
        used = [f.out for f in r.trace if f.out.policy]
        self.assertGreater(len(used), 100)
        for out in used:
            self.assertEqual(out.state, 2)                       # STATE_CORRIDOR_PID
            self.assertEqual((out.left_dir, out.right_dir), (fw.DIR_FORWARD, fw.DIR_FORWARD))
        self.assertGreater(sum(o.left_pwm + o.right_pwm for o in used) / len(used) / 2, 90 + 60)
        # Between two walls and with a side open (the firmware's heading hold).
        sides = [(f.telemetry.left, f.telemetry.right) for f in r.trace if f.out.policy]
        self.assertTrue(any(left > 25 or right > 25 for left, right in sides))
        self.assertTrue(any(left <= 25 and right <= 25 for left, right in sides))
        # Turns, nodes and the pick-up stay the firmware's.
        self.assertTrue(any(not f.out.policy and f.out.state != 2 for f in r.trace))

    def test_no_correction_drives_as_the_firmware(self):
        """The policy builds on the PID: an action of 0 is the PID's own PWM.
        In safe nothing else changes; demon's active wall brake is off while
        a policy drives (firmware/patches/0003)."""
        maze = mz.generate(4, 4, seed=2)
        own = sim.run(maze, seed=2, profile=fw.PROFILE_SAFE, trace=True)
        zero = sim.run(maze, seed=2, profile=fw.PROFILE_SAFE, trace=True, policy=lambda d: (0, 0))
        self.assertTrue(any(f.out.policy for f in zero.trace))
        self.assertEqual([f.out.motors for f in own.trace], [f.out.motors for f in zero.trace])
        self.assertEqual((own.outcome, own.score), (zero.outcome, zero.score))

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
        self.assertEqual(rl_env.to_pwm([0, 0], 120, 97), (120, 97))   # the PID's own
        self.assertEqual(rl_env.to_pwm([1, 0], 200, 200), (255, 255))
        self.assertEqual(rl_env.to_pwm([-1, 0], 90, 90), (rl_env.PWM_FLOOR, rl_env.PWM_FLOOR))
        self.assertEqual(rl_env.to_pwm([0.5, 0], 90, 90), (154, 154))
        self.assertEqual(rl_env.to_pwm([-1, 0], 20, 90), (20, rl_env.PWM_FLOOR))  # never below the PID's
        left, right = rl_env.to_pwm([0, 1], 120, 120)
        self.assertLess(left, right)                             # positive steers left
        for a in ([5, -5], [-3, 3], [0.2, -0.7]):
            for pwm in rl_env.to_pwm(a, 120, 120):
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
        # At least FAIL_SCORE in all, whenever it failed: failing early saves nothing.
        self.assertLessEqual(total, -rl_env.FAIL_SCORE + 1e-6)
        env.close()

    def test_failure_after_a_costly_attempt_costs_the_penalty_more(self):
        env = rl_env.MazeEnv()
        env.reset(options={"maze_seed": 1, "profile": "safe"})
        env._return = -(rl_env.FAIL_SCORE + 30)                   # already past FAIL_SCORE
        d = env._decision
        result = sim.RunResult(outcome=sim.STUCK, score=None, timed=None, search_time=None,
                               time=d.t - sim.START_AT, touches_search=d.touches, touches_return=0,
                               profile=0, seed=1)
        reward = env._end(d, result)[1]
        self.assertAlmostEqual(reward, -rl_env.FAIL_PENALTY, places=6)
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
