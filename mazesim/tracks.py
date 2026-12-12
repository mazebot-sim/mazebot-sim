"""Hand-built tracks, by name.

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

TRACKS = {
    "test": lambda: mz.from_paths([_TEST_MAIN, *_TEST_BRANCHES, _TEST_GOAL], cell=mz.CELL),
}


def track(name: str) -> mz.Maze:
    """A new copy of a named track."""
    if name not in TRACKS:
        raise KeyError(f"no track {name!r}; there are {', '.join(sorted(TRACKS))}")
    return TRACKS[name]()
