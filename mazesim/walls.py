"""Wall contact: the robot's outline against the maze's walls.

Every step the outline is checked against the walls near the robot; where it
overlaps one, the robot is pushed straight back out, so motion into a wall is
lost and motion along it remains (it slides). Crude, but enough to see
whether the firmware recovers; the scraping itself is not validated
(docs/DESIGN.md, "Wall contact"). The competition counts every touch as +5 s
[5.4]; `Contacts` counts them as a judge would and tells when the robot is
stuck.
"""
from __future__ import annotations

import math
from dataclasses import replace

from .params import G05, RobotParams
from .robot import RobotState, outline

TOUCH_GAP = 0.5      # s without contact before a new contact counts as a new touch
STUCK_TIME = 5.0     # s pressed against a wall without moving: stuck, the run ends
STUCK_MOVE = 0.01    # m; moving less than this ...
STUCK_TURN = math.radians(10)  # ... and turning less than this counts as not moving.
                     # Jammed in a corner, the pull still turns the robot ~0.85 deg/s
MAX_PUSHES = 8       # rounds of push-out per step: a corner can sit in two walls


class WallIndex:
    """The walls near each cell, so a check looks at a handful of walls, not
    the whole maze. The robot (at most ~19 cm from its centre) never reaches
    past the neighbouring cells."""

    def __init__(self, maze):
        self.cell = maze.cell
        self.near = {}
        for seg in maze.wall_segments():
            (x1, y1), (x2, y2) = seg
            c0, c1 = sorted((self._index(x1), self._index(x2)))
            r0, r1 = sorted((self._index(y1), self._index(y2)))
            for c in range(c0 - 1, c1 + 2):
                for r in range(r0 - 1, r1 + 2):
                    self.near.setdefault((c, r), []).append(seg)

    def _index(self, v):
        return math.floor(v / self.cell)

    def walls_near(self, x, y):
        return self.near.get((self._index(x), self._index(y)), [])


def _overlap(poly, seg):
    """Smallest push (dx, dy) that takes a convex polygon off a segment, or
    None if they do not overlap (separating axis test)."""
    (ax, ay), (bx, by) = seg
    axes = [(-(by - ay), bx - ax)]
    for i in range(len(poly)):
        (px, py), (qx, qy) = poly[i], poly[(i + 1) % len(poly)]
        axes.append((-(qy - py), qx - px))
    best = None
    for nx, ny in axes:
        length = math.hypot(nx, ny)
        if length == 0:
            continue
        nx, ny = nx / length, ny / length
        proj = [x * nx + y * ny for x, y in poly]
        pmin, pmax = min(proj), max(proj)
        s1, s2 = ax * nx + ay * ny, bx * nx + by * ny
        smin, smax = min(s1, s2), max(s1, s2)
        if pmax <= smin or smax <= pmin:
            return None                         # a separating axis
        back, ahead = pmax - smin, smax - pmin  # push along -n or +n
        depth, sign = (back, -1.0) if back < ahead else (ahead, 1.0)
        if best is None or depth < best[0]:
            best = (depth, sign * nx, sign * ny)
    return best[1] * best[0], best[2] * best[0]


def _shift(poly, dx, dy):
    return [(x + dx, y + dy) for x, y in poly]


def _axes(polys, seg):
    (ax, ay), (bx, by) = seg
    out = [(-(by - ay), bx - ax)]
    for poly in polys:
        for i in range(len(poly)):
            (px, py), (qx, qy) = poly[i], poly[(i + 1) % len(poly)]
            out.append((-(qy - py), qx - px))
    unit = []
    for nx, ny in out:
        length = math.hypot(nx, ny)
        if length:
            unit += [(nx / length, ny / length), (-nx / length, -ny / length)]
    return unit


def _push_off(polys, seg):
    """Smallest push that takes the whole outline (body and fork) off one
    wall, or None if it does not overlap it. Pushing the parts one at a time
    fails when a wall's end sits in the notch beside the fork: the body and
    the fork would push opposite ways."""
    over = [p for p in polys if _overlap(p, seg)]
    if not over:
        return None
    (ax, ay), (bx, by) = seg
    best = None
    for nx, ny in _axes(polys, seg):
        smax = max(ax * nx + ay * ny, bx * nx + by * ny)
        t = max(smax - min(x * nx + y * ny for x, y in p) for p in over) + 1e-9
        if best is not None and t >= best[0]:
            continue
        if any(_overlap(_shift(p, nx * t, ny * t), seg) for p in polys):
            continue                    # frees one part by pushing the other in
        best = (t, nx * t, ny * t)
    return (best[1], best[2]) if best else None


def push_out(state: RobotState, walls: WallIndex, p: RobotParams = G05):
    """The state moved out of any wall it overlaps, and whether it touched one."""
    touched = False
    for _ in range(MAX_PUSHES):
        moved = False
        polys = outline(state, p)
        for seg in walls.walls_near(state.x, state.y):
            push = _push_off(polys, seg)
            if push is None:
                continue
            touched = moved = True
            state = replace(state, x=state.x + push[0], y=state.y + push[1])
            polys = [_shift(q, *push) for q in polys]
        if not moved:
            break
    return state, touched


class Contacts:
    """Counts touches and notices when the robot is stuck. A touch counts
    when contact starts after at least TOUCH_GAP without contact; stuck is
    STUCK_TIME of contact without moving."""

    def __init__(self):
        self.touches = 0
        self.stuck = False
        self.touch_points = []          # (t, x, y) of each counted touch
        self._last_contact = None       # time of the last step in contact
        self._anchor = None             # (t, x, y, theta) since which it has not moved

    def update(self, t, state: RobotState, in_contact: bool):
        if not in_contact:
            self._anchor = None
            return
        if self._last_contact is None or t - self._last_contact >= TOUCH_GAP:
            self.touches += 1
            self.touch_points.append((t, state.x, state.y))
        self._last_contact = t
        a = self._anchor
        if (a is None or math.hypot(state.x - a[1], state.y - a[2]) > STUCK_MOVE
                or abs(state.theta - a[3]) > STUCK_TURN):
            self._anchor = (t, state.x, state.y, state.theta)
        elif t - a[0] >= STUCK_TIME:
            self.stuck = True
