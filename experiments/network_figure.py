"""The README's picture of the learned policy (docs/images/network.png): the
network as trained, every weight a line, coloured by its sign and drawn as
strong as it is large.

    uv run python -m experiments.network_figure runs/steady/best_demon.zip docs/images/network.png

It writes network.png for light pages and network-dark.png for dark ones,
both with no background.
"""
from __future__ import annotations

import argparse
import os

# The observation (rl/env.py), grouped: a name, its parts, how many inputs.
INPUTS = [("Wall distances", "left, right, front, rear", 4),
          ("Wall distances one step before", "left, right, front", 3),
          ("Heading error", "", 1),
          ("Last motor commands", "left, right", 2),
          ("On the way back", "", 1),
          ("Next move on the route", "straight, right, back, left, none", 5),
          ("Run profile", "demon or not", 1)]
OUTPUTS = ["Speed correction", "Steering correction"]
HEADS = [("Inputs", "17 values"), ("Hidden layer 1", "32 neurons, tanh"),
         ("Hidden layer 2", "32 neurons, tanh"), ("Outputs", "2 values")]

# Per theme: page, text, muted text, rule, node, positive weight, negative
# weight. The blue and orange are the results chart's.
THEMES = {"light": ("#ffffff", "#191919", "#6b6b6b", "#c8c8c8", "#4a4a4a", "#257de0", "#f47230"),
          "dark":  ("#0d1117", "#e6edf3", "#9198a1", "#3d444d", "#c9d1d9", "#338ced", "#e76624")}


def positions(n: int, top: float, bottom: float) -> list[float]:
    """n heights spread evenly from top to bottom."""
    return [top - (top - bottom) * i / (n - 1) for i in range(n)] if n > 1 else [(top + bottom) / 2]


def draw(plt, layers: list, theme: str, path: str) -> None:
    page, text, muted, rule, node, c_pos, c_neg = THEMES[theme]
    sizes = [len(layers[0][0][0])] + [len(w) for w, _ in layers]           # 17, 32, 32, 2
    xs = [0.0, 1.25, 2.5, 3.75]
    ys = [positions(sizes[0], 0.86, 0.06), positions(sizes[1], 0.88, 0.04),
          positions(sizes[2], 0.88, 0.04), positions(sizes[3], 0.58, 0.36)]
    fig, ax = plt.subplots(figsize=(12, 6.4), dpi=200)           # sharp at 2x on GitHub
    ax.set_axis_off()
    ax.set_xlim(-1.8, 4.9)
    ax.set_ylim(-0.1, 1.04)

    for k, (w, _) in enumerate(layers):                                    # w[out][in]
        biggest = max(abs(v) for row in w for v in row)
        for i, row in enumerate(w):
            for j, v in enumerate(row):
                strength = abs(v) / biggest
                if strength < 0.08:
                    continue                                               # the faintest only blur
                ax.plot([xs[k], xs[k + 1]], [ys[k][j], ys[k + 1][i]], lw=0.4 + 1.2 * strength,
                        color=c_pos if v > 0 else c_neg, alpha=0.08 + 0.55 * strength ** 1.5,
                        zorder=1, solid_capstyle="round")
    for k in range(4):
        ax.scatter([xs[k]] * sizes[k], ys[k], s=70 if k in (0, 3) else 34, color=node,
                   edgecolors=page, linewidths=1.6, zorder=3)

    for x, (head, sub) in zip(xs, HEADS, strict=True):
        ax.text(x, 1.0, head, ha="center", va="bottom", fontsize=11, color=text,
                fontweight="bold")
        ax.text(x, 0.985, sub, ha="center", va="top", fontsize=9, color=muted)

    i = 0
    for name, parts, n in INPUTS:
        top, bottom = ys[0][i], ys[0][i + n - 1]
        mid = (top + bottom) / 2
        if n > 1:
            ax.plot([-0.12, -0.12], [top, bottom], color=rule, lw=1.2, solid_capstyle="round")
        if parts:
            ax.text(-0.2, mid + 0.004, name, ha="right", va="bottom", fontsize=9.5, color=text)
            ax.text(-0.2, mid - 0.004, parts, ha="right", va="top", fontsize=8.5, color=muted)
        else:
            ax.text(-0.2, mid, name, ha="right", va="center", fontsize=9.5, color=text)
        i += n
    for y, name in zip(ys[3], OUTPUTS, strict=True):
        ax.text(3.9, y, name, ha="left", va="center", fontsize=9.5, color=text)
    ax.text(3.9, ys[3][-1] - 0.06, "added to the PID's\nmotor commands", ha="left", va="top",
            fontsize=8.5, color=muted, linespacing=1.3)

    y = -0.06                                                              # legend
    for x0, colour, label in ((0.25, c_pos, "positive weight"), (1.5, c_neg, "negative weight")):
        ax.plot([x0, x0 + 0.18], [y, y], color=colour, lw=2.2, solid_capstyle="round")
        ax.text(x0 + 0.25, y, label, ha="left", va="center", fontsize=9, color=text)
    ax.text(2.75, y, "the stronger the line, the larger the weight", ha="left",
            va="center", fontsize=9, color=muted)

    fig.subplots_adjust(left=0, right=1, top=1, bottom=0)
    fig.savefig(path, transparent=True)          # every colour: fewer blur the faint lines
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("model", help="a trained model (.zip)")
    ap.add_argument("out", help="the image to write, e.g. docs/images/network.png")
    args = ap.parse_args(argv)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from rl.env import load
    from rl.export import layers

    weights = layers(load(args.model))
    base, ext = os.path.splitext(args.out)
    for theme, suffix in (("light", ""), ("dark", "-dark")):
        draw(plt, weights, theme, base + suffix + ext)
    print(f"written to {base}{ext} and {base}-dark{ext}")


if __name__ == "__main__":
    main()
