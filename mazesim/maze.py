"""Random mazes that follow the competition's track rules (Ban- och tävlingsspecifikation
ver 1.0, 2026-11-30, reviewed, not yet signed as approved):

- corridors one cell wide, 40 +- 2 cm: each maze draws its width [2.9];
  only 90 degree turns, no rooms [2.10]
- no loops [2.8]: the open passages form a tree
- no U over one cell: two turns the same way in neighbouring cells, which
  the firmware rules out (it blanks the side it turned towards for 50 cm,
  SM_TURN_SIDE_BLANK_MM: "no two corridors share a wall on this track").
  In a 2x2 block of cells at most two of its four passages are open, so
  some cells stay unused, solid, as on the real track
- the entrance leads straight in: its cell opens only ahead, as the
  firmware assumes (in_maze; a turn there would sweep the tape sensor over
  the start line)
- at most one four-way crossing [2.11]
- dead ends allowed [2.12]; the goal sits at the end of one [3.3]
- one entrance, which is also the exit [2.7], with the start/finish line
  across it [2.6]; the goal's object and tape T as in figure 2 [3.3-3.6]

Cells are (col, row), with row 0 at the bottom. Directions are N, E, S, W.
Walls are lines with no thickness, so a cell's side is the corridor width.
"""
from __future__ import annotations

import random
from dataclasses import dataclass, field
from itertools import pairwise

CELL = 0.40                # metres, nominal corridor width [2.9]
WIDTH_MIN, WIDTH_MAX = 0.38, 0.42   # each maze draws its width in this range [2.9]

# Tape and goal, from ver 1.0 (figures 1 and 2; the figures are not to scale).
START_LINE_LENGTH = 0.08   # start/finish line across the entrance, centred, ~8 cm
                           # long: narrower than the ~11 cm tape sensor [2.6, figure 1]
T_BAR_WIDTH = 0.08         # the goal T's cross bar, centred between the walls [3.4, figure 2]
T_TO_OBJECT = 0.05         # cross bar to the object's near edge, the fork's length [3.6]
OBJECT_FROM_END = 0.20     # end wall to the object's centre; as far from all three walls
                           # [3.3, figure 2]
OBJECT_SIZE = 0.05         # guess: the square in figure 2 (not to scale); its size is not given
TAPE_WIDTH = 0.019         # guess: black electrical tape [2.5] is usually 19 mm wide
T_STEM_LENGTH = 0.08       # guess: the stem in figure 2 is about as long as the 8 cm bar
ENTRANCE_STUB = 0.30       # guess: the entrance's side walls go on this far outside the
                           # maze, room for the robot behind the line (figure 1 shows walls
                           # beside the line and past it)

N, E, S, W = "N", "E", "S", "W"
STEP = {N: (0, 1), E: (1, 0), S: (0, -1), W: (-1, 0)}
OPPOSITE = {N: S, S: N, E: W, W: E}


@dataclass
class Maze:
    cols: int
    rows: int
    open: dict = field(default_factory=dict)   # cell -> set of open directions
    entrance: tuple = (0, 0)                     # cell at the edge
    entrance_dir: str = S                        # side of that cell open to the outside
    goal: tuple = (0, 0)                         # a dead end
    cell: float = CELL                           # corridor width, metres

    def neighbours(self, cell):
        c, r = cell
        for d, (dc, dr) in STEP.items():
            n = (c + dc, r + dr)
            if 0 <= n[0] < self.cols and 0 <= n[1] < self.rows:
                yield d, n

    def degree(self, cell) -> int:
        """Open sides inside the maze (the entrance's outside side not counted)."""
        return len(self.open[cell] - ({self.entrance_dir} if cell == self.entrance else set()))

    def wall_segments(self):
        """Walls as ((x1, y1), (x2, y2)) in metres: every closed cell side, once."""
        w = self.cell
        segs = []
        for (c, r), dirs in self.open.items():
            x0, y0, x1, y1 = c * w, r * w, (c + 1) * w, (r + 1) * w
            sides = {N: ((x0, y1), (x1, y1)), E: ((x1, y0), (x1, y1)),
                     S: ((x0, y0), (x1, y0)), W: ((x0, y0), (x0, y1))}
            for d, seg in sides.items():
                if d in dirs:
                    continue
                # Shared sides once: only S and W of each cell, plus the outer N and E.
                if d == N and r < self.rows - 1:
                    continue
                if d == E and c < self.cols - 1:
                    continue
                segs.append(seg)
        return segs + self._entrance_stub()

    def _side(self, cell, d):
        """Midpoint of a cell's side, and the unit vector pointing out of it."""
        c, r = cell
        ux, uy = STEP[d]
        return ((c + 0.5 + ux / 2) * self.cell, (r + 0.5 + uy / 2) * self.cell), (ux, uy)

    def _entrance_stub(self):
        """The entrance's side walls, continued ENTRANCE_STUB outside the maze."""
        (mx, my), (ux, uy) = self._side(self.entrance, self.entrance_dir)
        px, py = -uy, ux                                  # along the opening
        h = self.cell / 2
        out = (mx + ux * ENTRANCE_STUB, my + uy * ENTRANCE_STUB)
        return [((mx + px * s * h, my + py * s * h), (out[0] + px * s * h, out[1] + py * s * h))
                for s in (1, -1)]

    def object_position(self):
        """Centre of the object at the goal: OBJECT_FROM_END from the end wall,
        centred between the side walls [3.3]."""
        (open_dir,) = self.open[self.goal]
        (ex, ey), (ux, uy) = self._side(self.goal, OPPOSITE[open_dir])   # end wall
        return ex - ux * OBJECT_FROM_END, ey - uy * OBJECT_FROM_END

    def tape(self):
        """Tape on the floor as axis-aligned rectangles (x0, y0, x1, y1):
        the start/finish line, then the goal T's cross bar and stem."""
        def rect(cx, cy, along, across, ux, uy):
            hx, hy = (along if ux else across) / 2, (across if ux else along) / 2
            return (cx - hx, cy - hy, cx + hx, cy + hy)

        (mx, my), (ux, uy) = self._side(self.entrance, self.entrance_dir)
        line = rect(mx - ux * TAPE_WIDTH / 2, my - uy * TAPE_WIDTH / 2,
                    TAPE_WIDTH, START_LINE_LENGTH, ux, uy)   # inside the maze, at its edge

        (open_dir,) = self.open[self.goal]
        ux, uy = STEP[OPPOSITE[open_dir]]                     # towards the end wall
        ox, oy = self.object_position()
        near = OBJECT_SIZE / 2 + T_TO_OBJECT                  # object centre to the bar's near edge
        bar_c = near + TAPE_WIDTH / 2
        stem_c = near + TAPE_WIDTH + T_STEM_LENGTH / 2
        bar = rect(ox - ux * bar_c, oy - uy * bar_c, TAPE_WIDTH, T_BAR_WIDTH, ux, uy)
        stem = rect(ox - ux * stem_c, oy - uy * stem_c, T_STEM_LENGTH, TAPE_WIDTH, ux, uy)
        return [line, bar, stem]


def from_paths(paths, entrance_dir: str = S, cell: float = CELL) -> Maze:
    """A hand-built maze: each path a list of neighbouring cells, the passages
    between them open. The first path's first cell is the entrance; the goal
    is the last cell of the last path. Cells on no path stay closed."""
    cells = [c for path in paths for c in path]
    cols, rows = max(c for c, _ in cells) + 1, max(r for _, r in cells) + 1
    maze = Maze(cols, rows, open={(c, r): set() for c in range(cols) for r in range(rows)},
                entrance=paths[0][0], entrance_dir=entrance_dir, goal=paths[-1][-1], cell=cell)
    for path in paths:
        for a, b in pairwise(path):
            d = next(d for d, (dc, dr) in STEP.items() if (a[0] + dc, a[1] + dr) == b)
            maze.open[a].add(d)
            maze.open[b].add(OPPOSITE[d])
    maze.open[maze.entrance].add(entrance_dir)
    return maze


def generate(cols: int, rows: int, seed: int | None = None, width: float | None = None) -> Maze:
    """A random maze: randomised depth-first search from the entrance,
    refusing a passage that would make a U over one cell (`makes_u`) and a
    fourth passage into a cell once one four-way crossing exists. Cells the
    search cannot reach stay unused. The goal is the dead end farthest from the entrance. The corridor
    width is drawn last, so a seed gives the same layout as before widths
    were random; `width` fixes it instead."""
    rng = random.Random(seed)
    maze = Maze(cols, rows, open={(c, r): set() for c in range(cols) for r in range(rows)})
    maze.entrance = (rng.randrange(cols), 0)
    maze.entrance_dir = S
    maze.open[maze.entrance].add(S)

    # The entrance cell opens only straight ahead (N), to the next cell.
    ahead = (maze.entrance[0], 1)
    maze.open[maze.entrance].add(N)
    maze.open[ahead].add(S)
    four_way = 0
    visited = {maze.entrance, ahead}
    stack = [ahead]
    while stack:
        cell = stack[-1]
        options = [(d, n) for d, n in maze.neighbours(cell) if n not in visited]
        rng.shuffle(options)
        moved = False
        for d, n in options:
            if len(maze.open[cell]) == 3 and four_way >= 1:
                break   # this cell would become a second four-way crossing
            if makes_u(maze, cell, d):
                continue
            if len(maze.open[cell]) == 3:
                four_way += 1
            maze.open[cell].add(d)
            maze.open[n].add(OPPOSITE[d])
            visited.add(n)
            stack.append(n)
            moved = True
            break
        if not moved:
            stack.pop()

    dist = distances(maze, maze.entrance)
    dead_ends = [c for c in dist if maze.degree(c) == 1 and c != maze.entrance]
    maze.goal = max(dead_ends, key=lambda c: dist[c]) if dead_ends else maze.entrance
    maze.cell = width if width is not None else rng.uniform(WIDTH_MIN, WIDTH_MAX)
    return maze


def _blocks(maze: Maze, cell, d):
    """Lower-left cells of the 2x2 blocks that hold the passage from cell to d."""
    (c, r), (dc, dr) = cell, STEP[d]
    c0, r0 = min(c, c + dc), min(r, r + dr)
    corners = [(c0, r0 - 1), (c0, r0)] if dc else [(c0 - 1, r0), (c0, r0)]
    return [(bc, br) for bc, br in corners if 0 <= bc < maze.cols - 1 and 0 <= br < maze.rows - 1]


def _block_passages(maze: Maze, block) -> int:
    bc, br = block
    return ((E in maze.open[(bc, br)]) + (E in maze.open[(bc, br + 1)])
            + (N in maze.open[(bc, br)]) + (N in maze.open[(bc + 1, br)]))


def makes_u(maze: Maze, cell, d) -> bool:
    """Opening the passage from cell towards d would give a 2x2 block three
    passages: two turns the same way in neighbouring cells."""
    return any(_block_passages(maze, b) >= 2 for b in _blocks(maze, cell, d))


def distances(maze: Maze, start) -> dict:
    """Corridor distance in cells from start to every reachable cell."""
    dist = {start: 0}
    queue = [start]
    while queue:
        cell = queue.pop(0)
        for d in sorted(maze.open[cell]):     # sets have no fixed order between runs
            if cell == maze.entrance and d == maze.entrance_dir:
                continue
            n = (cell[0] + STEP[d][0], cell[1] + STEP[d][1])
            if n not in dist:
                dist[n] = dist[cell] + 1
                queue.append(n)
    return dist


def check_rules(maze: Maze) -> list:
    """Track-rule violations, empty if the maze is valid."""
    problems = []
    used = [c for c in maze.open if maze.degree(c) > 0 or c == maze.entrance]
    passages = sum(maze.degree(c) for c in maze.open) // 2
    reach = distances(maze, maze.entrance)
    if len(reach) != len(used):
        problems.append(f"only {len(reach)} of {len(used)} used cells reachable")
    if passages != len(used) - 1:
        problems.append(f"{passages} passages for {len(used)} cells: not a tree (a loop)")
    for bc in range(maze.cols - 1):
        for br in range(maze.rows - 1):
            if _block_passages(maze, (bc, br)) >= 3:
                problems.append(f"a U over one cell in the block at {(bc, br)}")
    four_ways = sum(1 for c in maze.open if maze.degree(c) == 4)
    if four_ways > 1:
        problems.append(f"{four_ways} four-way crossings, at most 1 allowed")
    if maze.open[maze.entrance] != {maze.entrance_dir, OPPOSITE[maze.entrance_dir]}:
        problems.append("the entrance does not lead straight in")
    if maze.goal == maze.entrance or maze.degree(maze.goal) != 1:
        problems.append("the goal is not at the end of a dead end")
    for (c, r), dirs in maze.open.items():
        for d in dirs:
            if (c, r) == maze.entrance and d == maze.entrance_dir:
                continue
            n = (c + STEP[d][0], r + STEP[d][1])
            if n not in maze.open or OPPOSITE[d] not in maze.open[n]:
                problems.append(f"passage {(c, r)} {d} is one-sided or leaves the maze")
    return problems
