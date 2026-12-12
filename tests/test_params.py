import random
import unittest
from dataclasses import fields

from mazesim.params import G05, RANDOMISED, RobotParams, randomised


def names(key):
    return key if isinstance(key, tuple) else (key,)


class TestRandomised(unittest.TestCase):
    def test_every_range_names_a_value(self):
        known = {f.name for f in fields(RobotParams)}
        for key, (low, high, how) in RANDOMISED.items():
            self.assertLess(low, high, key)
            self.assertIn(how, ("set", "scale"))
            for name in names(key):
                self.assertIn(name, known)

    def test_draws_within_the_ranges(self):
        rng = random.Random(3)
        for _ in range(200):
            q = randomised(rng)
            for key, (low, high, how) in RANDOMISED.items():
                for name in names(key):
                    v = getattr(q, name)
                    if how == "scale":
                        v /= getattr(G05, name)
                    self.assertTrue(low - 0.5 <= v <= high + 0.5 if isinstance(getattr(G05, name), int)
                                    else low <= v <= high, (name, v))
                    self.assertIs(type(getattr(q, name)), type(getattr(G05, name)), name)

    def test_one_factor_for_a_group(self):
        q = randomised(random.Random(1))
        self.assertAlmostEqual(q.pull_curve / G05.pull_curve,
                               q.pull_curve_per_speed / G05.pull_curve_per_speed)

    def test_repeatable_and_the_rest_untouched(self):
        a, b = randomised(random.Random(5)), randomised(random.Random(5))
        self.assertEqual(a, b)
        drawn = {n for key in RANDOMISED for n in names(key)}
        for f in fields(RobotParams):
            if f.name not in drawn:
                self.assertEqual(getattr(a, f.name), getattr(G05, f.name), f.name)
        self.assertNotEqual(a, randomised(random.Random(6)))


if __name__ == "__main__":
    unittest.main()
