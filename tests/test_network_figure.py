import importlib.util
import os
import tempfile
import unittest

HAS_DEPS = all(importlib.util.find_spec(m) is not None for m in ("matplotlib", "torch"))


@unittest.skipUnless(HAS_DEPS, "needs the viz and rl extras")
class TestNetworkFigure(unittest.TestCase):
    def test_draws_both_themes_from_a_network(self):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        from experiments import network_figure
        from mazesim import firmware as fw

        def layer(n_out, n_in):
            return [[((i + j) % 5 - 2) / 4 for j in range(n_in)] for i in range(n_out)], [0.0] * n_out

        layers = [layer(fw.POLICY_H1, fw.POLICY_OBS), layer(fw.POLICY_H2, fw.POLICY_H1),
                  layer(fw.POLICY_ACT, fw.POLICY_H2)]
        self.assertEqual(sum(entry[-1] for entry in network_figure.INPUTS), fw.POLICY_OBS)
        with tempfile.TemporaryDirectory() as d:
            for theme in network_figure.THEMES:
                path = os.path.join(d, f"{theme}.png")
                network_figure.draw(plt, layers, theme, path)
                self.assertGreater(os.path.getsize(path), 1000)


if __name__ == "__main__":
    unittest.main()
