"""Hand-built tracks, by name (mazesim/mazes.py: track:NAME).

`demo` is the track to show the project on (the README's GIF): 7 x 9, the
largest the team can build, and as hard as one gets. The goal is two cells
from the entrance, but the way there winds 46 cells through the whole
maze: 21 turns (12 left and 9 right on the way back), the four-way
crossing, T-crossings driven straight through, and 8 dead ends off the
search. Generated (seed 20003773) and frozen here, chosen from 20 000 for
its length, turns and dead ends, and because firmware and policy finish
it, safe and demon, with the robot as measured and with ten robots drawn.
On 2026-12-16 (firmware/patches 0001-0007, runs/steady best_demon.zip),
demon: the firmware 54.4 s with a touch on the way back, the policy 47.1 s
without one.

`test` is the comparison track: every training is replayed on it before and
after (experiments/test_track.py), so a change in how the robot drives can
be watched on the same maze. 7 x 9 cells, the largest the team can build
(drawn by the team 2026-12-12). Cells are (col, row), row 0 at the bottom:

    row 8      . . . . 10 ---- 11 goal (the T at the east end)
    row 7      . . 6'. |
    row 6      . 5 -6- - 7 -- 9            7: the four-way crossing
    row 5      . | . . |
    row 4    4'- 4 . 8'- 8 -- 8'
    row 3      . | . . . . .
    row 2      . 3 - 3'. . . .
    row 1      . 2 . . . . .
    row 0      . 1 (entrance, from the south)
             c0 c1 c2 c3 c4 c5 c6

What it asks of the robot:
- a 2.4 m straight from the start: speed, and staying straight;
- dead ends off the search (3', 4', 6', 9, the two 8'): rotating 180 degrees
  and coming back out;
- on the way back a right turn (at 7) and a left turn (at 5), and two
  T-crossings driven straight through (4 and 3 on the long straight);
- the goal two cells into a dead end: backing out to a node.
"""
from __future__ import annotations

from . import maze as mz

# The way in and out, then the side branches, then the goal's last cell.
_TEST_MAIN = [(1, 0), (1, 1), (1, 2), (1, 3), (1, 4), (1, 5), (1, 6), (2, 6), (3, 6), (4, 6),
              (4, 7), (4, 8), (5, 8)]
_TEST_BRANCHES = [
    [(1, 2), (2, 2)],                       # 3': a short dead end to the east
    [(1, 4), (0, 4)],                       # 4': a short dead end to the west
    [(2, 6), (2, 7)],                       # 6': north off the corridor to 7
    [(4, 6), (5, 6)],                       # 9: east of the crossing
    [(4, 6), (4, 5), (4, 4), (3, 4)],       # south of the crossing to the T at 8, west
    [(4, 4), (5, 4)],                       # and east
]
_TEST_GOAL = [(5, 8), (6, 8)]

_DEMO_MAIN = [(1, 0), (1, 1), (2, 1), (3, 1), (3, 0), (4, 0), (5, 0), (6, 0), (6, 1), (6, 2),
              (5, 2), (5, 3), (4, 3), (3, 3), (2, 3), (2, 4), (2, 5), (2, 6), (3, 6), (4, 6),
              (4, 5), (4, 4), (5, 4), (6, 4), (6, 5), (6, 6), (6, 7), (5, 7), (5, 8), (4, 8),
              (3, 8), (2, 8), (1, 8), (0, 8), (0, 7), (0, 6), (0, 5), (0, 4), (1, 4), (1, 3),
              (1, 2), (2, 2), (3, 2), (4, 2), (4, 1), (5, 1)]
_DEMO_BRANCHES = [
    [(4, 6), (5, 6)],                       # the four-way crossing at (4, 6): east
    [(4, 6), (4, 7)],                       # and north
    [(2, 5), (1, 5)],
    [(2, 8), (2, 7)],
    [(1, 2), (0, 2), (0, 1), (0, 0)],       # the longest dead end, next to the entrance
    [(6, 4), (6, 3)],
    [(4, 4), (3, 4)],
    [(0, 6), (1, 6)],
]
_DEMO_GOAL = [(4, 1), (5, 1)]

TRACKS = {
    "test": lambda: mz.from_paths([_TEST_MAIN, *_TEST_BRANCHES, _TEST_GOAL], cell=mz.CELL),
    "demo": lambda: mz.from_paths([_DEMO_MAIN, *_DEMO_BRANCHES, _DEMO_GOAL], cell=mz.CELL),
}


def track(name: str) -> mz.Maze:
    """A new copy of a named track."""
    if name not in TRACKS:
        raise KeyError(f"no track {name!r}; there are {', '.join(sorted(TRACKS))}")
    return TRACKS[name]()
