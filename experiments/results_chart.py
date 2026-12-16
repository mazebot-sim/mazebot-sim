"""The README's results chart (docs/images/results.png): every firmware fix
in turn, then the learned policy, on the test mazes.

Each step is a batch file in runs/. The firmware steps switch the later
patches off with MAZEFW_DEFS (the commands are in docs/reference.md,
"README results"); the policy step is one batch per profile with its
chosen checkpoint:

    uv run python -m experiments.results_chart docs/images/results.png
"""
from __future__ import annotations

import argparse
import csv
import os
import statistics as st

STEPS = [("Firmware as written", ["readme_s0"]),
         ("+ heading from the walls", ["readme_s1"]),
         ("+ 180° towards the room", ["readme_s2"]),
         ("+ faster turns", ["readme_s3"]),
         ("+ steadier corridor PID", ["readme_s4"]),
         ("+ learned policy", ["readme_ai_safe", "readme_ai_demon"])]
FAIL_SCORE = 120.0                      # as validation ranks a failed attempt
GRAY, BLUE, ORANGE = "#9c9c9c", "#257de0", "#f47230"
COLORS = [GRAY, BLUE, BLUE, BLUE, BLUE, ORANGE]
PANELS = [("score", "Score per attempt (s), lower is better", "{:.1f}"),
          ("touches", "Wall touches per finished attempt", "{:.2f}"),
          ("finished", "Attempts finished (%)", "{:.0f} %"),
          ("wayback", "Timed way back (s), without penalties", "{:.1f}")]


def summary(rows: list[dict]) -> dict[str, float]:
    """Score per attempt, touches and way back per finished one, % finished."""
    done = [r for r in rows if r["outcome"] == "finished"]
    return {"score": st.mean(float(r["score"]) if r["outcome"] == "finished" else FAIL_SCORE
                             for r in rows),
            "touches": st.mean(int(r["touches_search"]) + int(r["touches_return"]) for r in done),
            "finished": 100 * len(done) / len(rows),
            "wayback": st.mean(float(r["timed"]) for r in done)}


def load(names: list[str], folder: str) -> list[dict]:
    rows = []
    for n in names:
        with open(os.path.join(folder, f"batch_{n}.csv"), newline="") as f:
            rows += list(csv.DictReader(f))
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out", help="the image to write, e.g. docs/images/results.png")
    ap.add_argument("--runs", default="runs", help="folder of the batch files")
    args = ap.parse_args(argv)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    sums = [summary(load(names, args.runs)) for _, names in STEPS]
    labels = [label for label, _ in STEPS]
    plt.rcParams.update({"font.size": 11})
    fig, axes = plt.subplots(2, 2, figsize=(12, 6.6), dpi=150)
    for ax, (key, title, fmt) in zip(axes.flat, PANELS, strict=True):
        v = [s[key] for s in sums]
        y = list(range(len(v)))[::-1]
        ax.barh(y, v, color=COLORS, height=0.62)
        for yi, vi in zip(y, v, strict=True):
            ax.text(vi + max(v) * 0.015, yi, fmt.format(vi), va="center", fontsize=10, color="#191919")
        ax.set_yticks(y, labels if ax in axes[:, 0] else [""] * len(y))
        ax.set_title(title, loc="left", fontsize=12, color="#191919", pad=8)
        ax.set_xlim(0, 112 if key == "finished" else max(v) * 1.18)
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.spines["bottom"].set_color("#cccccc")
        ax.tick_params(axis="x", colors="#666666")
        ax.tick_params(axis="y", length=0, colors="#191919")
        ax.grid(axis="x", color="#eeeeee")
        ax.set_axisbelow(True)
    fig.text(0.01, 0.01, "100 test mazes (4×4 to 7×9) × safe and demon profiles, robot values drawn "
             "per attempt; none of these mazes was used for tuning or training. A failed attempt "
             "counts 120 s.", fontsize=9, color="#666666")
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(args.out, facecolor="white")
    for (label, _), s in zip(STEPS, sums, strict=True):
        print(f"{label:26} " + "  ".join(f"{k} {v:.2f}" for k, v in s.items()))


if __name__ == "__main__":
    main()
