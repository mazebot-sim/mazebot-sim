"""A maze, the tape, the object and a driven path as an SVG picture.

Standard library only: the simulator core never imports matplotlib
(docs/DESIGN.md), and an SVG opens in any browser.
"""
from __future__ import annotations

from xml.sax.saxutils import escape

from . import maze as mz
from .params import G05, RobotParams
from .robot import outline

SCALE = 500          # pixels per metre
MARGIN = 0.10        # metres around the maze


def svg(maze: mz.Maze, path=(), touches=(), robots=(), title: str = "",
        p: RobotParams = G05) -> str:
    """The picture as SVG text. `path` is a list of (x, y), `touches` of
    (x, y) where a touch was counted, `robots` of RobotState to outline."""
    segs = maze.wall_segments()
    xs = [x for s in segs for x, _ in s]
    ys = [y for s in segs for _, y in s]
    x0, x1 = min(xs) - MARGIN, max(xs) + MARGIN
    y0, y1 = min(ys) - MARGIN, max(ys) + MARGIN
    w, h = (x1 - x0) * SCALE, (y1 - y0) * SCALE

    def pt(x, y):                       # metres, y up -> pixels, y down
        return f"{(x - x0) * SCALE:.1f},{(y1 - y) * SCALE:.1f}"

    out = [(f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.0f}" height="{h:.0f}" '
            f'viewBox="0 0 {w:.0f} {h:.0f}" font-family="sans-serif" font-size="14">'),
           f'<rect width="{w:.0f}" height="{h:.0f}" fill="white"/>']
    for rx0, ry0, rx1, ry1 in maze.tape():
        out.append(f'<polygon points="{pt(rx0, ry0)} {pt(rx1, ry0)} {pt(rx1, ry1)} {pt(rx0, ry1)}" '
                   f'fill="black"/>')
    ox, oy = maze.object_position()
    r = mz.OBJECT_SIZE / 2
    out.append(f'<polygon points="{pt(ox - r, oy - r)} {pt(ox + r, oy - r)} {pt(ox + r, oy + r)} '
               f'{pt(ox - r, oy + r)}" fill="#e33"/>')
    for (ax, ay), (bx, by) in segs:
        out.append(f'<line x1="{(ax - x0) * SCALE:.1f}" y1="{(y1 - ay) * SCALE:.1f}" '
                   f'x2="{(bx - x0) * SCALE:.1f}" y2="{(y1 - by) * SCALE:.1f}" '
                   f'stroke="#333" stroke-width="4" stroke-linecap="square"/>')
    if path:
        pts = " ".join(pt(x, y) for x, y in path)
        out.append(f'<polyline points="{pts}" fill="none" stroke="#1565c0" stroke-width="2"/>')
    for state in robots:
        for poly in outline(state, p):
            pts = " ".join(pt(x, y) for x, y in poly)
            out.append(f'<polygon points="{pts}" fill="#1565c0" fill-opacity="0.15" '
                       f'stroke="#1565c0" stroke-width="1.5"/>')
    for x, y in touches:
        cx, cy = pt(x, y).split(",")
        out.append(f'<circle cx="{cx}" cy="{cy}" r="7" fill="none" stroke="#f57c00" stroke-width="3"/>')
    if title:
        out.append(f'<text x="8" y="20">{escape(title)}</text>')
    out.append("</svg>")
    return "\n".join(out)


def save(filename: str, maze: mz.Maze, **kwargs) -> None:
    with open(filename, "w", encoding="utf-8") as f:
        f.write(svg(maze, **kwargs))


