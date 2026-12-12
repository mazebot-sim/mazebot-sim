"""Drives the robot along the shortest route to the goal of a random maze,
with the simulator's motion model and wall contact, and draws the result.

A stand-in driver until the firmware is in the loop (milestone 2): it knows
the robot's true position, turns on the spot at every corner and steers on
heading between them. It shows that a commanded path can be driven and that
wall touches are reported (milestone 1).

    uv run python -m experiments.drive_path --cols 6 --rows 4 --seed 3
"""
from __future__ import annotations

import argparse
import math
import os
from dataclasses import dataclass, field

from mazesim import maze as mz
from mazesim import plot, robot
from mazesim.params import G05, RobotParams
from mazesim.robot import BACKWARD, FORWARD, RobotState
from mazesim.walls import Contacts, WallIndex, push_out

DT = 0.005               # s, the simulator's step (docs/DESIGN.md, Timing)
DRIVE_PWM = 90
TURN_PWM, TURN_SLOW_PWM = 100, 66   # slow near the target: the spin starts at PWM ~60
STEER_PER_RAD = 230      # PWM difference per radian of heading error (~4 per degree)
STEER_MAX = 30
LOOKAHEAD = 0.15         # m along the route
STOP_BEFORE = 0.03       # m: cut the motors this early, the robot rolls on
TURN_DONE = math.radians(2.5)
TIMEOUT = 300.0          # s


@dataclass
class DriveResult:
    reached: bool
    stuck: bool
    time: float
    touches: int
    touch_points: list = field(default_factory=list)
    path: list = field(default_factory=list)       # (x, y) every 50 ms
    end: RobotState = None


def route(maze: mz.Maze):
    """Cell centres from the entrance to the goal, corners only."""
    parent = {maze.entrance: None}
    queue = [maze.entrance]
    while queue:
        cell = queue.pop(0)
        for d in maze.open[cell]:
            if cell == maze.entrance and d == maze.entrance_dir:
                continue
            n = (cell[0] + mz.STEP[d][0], cell[1] + mz.STEP[d][1])
            if n not in parent:
                parent[n] = cell
                queue.append(n)
    cells, cell = [], maze.goal
    while cell is not None:
        cells.append(cell)
        cell = parent[cell]
    cells.reverse()
    keep = [cells[0]] + [b for a, b, c in zip(cells, cells[1:], cells[2:])
                         if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1])] + [cells[-1]]
    return [((c + 0.5) * maze.cell, (r + 0.5) * maze.cell) for c, r in keep]


def start_pose(maze: mz.Maze, p: RobotParams = G05) -> RobotState:
    """Wholly behind the start line, pointing straight in [4.1]."""
    ux, uy = mz.STEP[maze.entrance_dir]                  # out of the maze
    c, r = maze.entrance
    mx, my = (c + 0.5 + ux / 2) * maze.cell, (r + 0.5 + uy / 2) * maze.cell
    back = p.front_reach + 0.01
    return RobotState(x=mx + ux * back, y=my + uy * back, theta=math.atan2(-uy, -ux))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def drive(maze: mz.Maze, p: RobotParams = G05) -> DriveResult:
    walls, contacts = WallIndex(maze), Contacts()
    state = start_pose(maze, p)
    points = route(maze)
    prev, target = (state.x, state.y), 0
    mode, t, path = "turn", 0.0, []
    step = 0
    while t < TIMEOUT and not contacts.stuck:
        wx, wy = points[target]
        if mode == "turn":
            err = _wrap(math.atan2(wy - state.y, wx - state.x) - state.theta)
            if abs(err) < TURN_DONE:
                mode, cmd = "drive", (0, FORWARD, 0, FORWARD)
            else:
                pwm = TURN_PWM if abs(err) > math.radians(20) else TURN_SLOW_PWM
                cmd = (pwm, BACKWARD, pwm, FORWARD) if err > 0 else (pwm, FORWARD, pwm, BACKWARD)
        elif mode == "drive":
            sx, sy = wx - prev[0], wy - prev[1]
            length = math.hypot(sx, sy) or 1.0
            ux, uy = sx / length, sy / length
            along = (state.x - prev[0]) * ux + (state.y - prev[1]) * uy
            if length - along < STOP_BEFORE:
                mode, cmd = "settle", (0, FORWARD, 0, FORWARD)
            else:
                ahead = min(length, along + LOOKAHEAD)
                lx, ly = prev[0] + ux * ahead, prev[1] + uy * ahead
                err = _wrap(math.atan2(ly - state.y, lx - state.x) - state.theta)
                diff = max(-STEER_MAX, min(STEER_MAX, round(STEER_PER_RAD * err)))
                cmd = (DRIVE_PWM - diff, FORWARD, DRIVE_PWM + diff, FORWARD)
        else:                                            # settle: wait until still
            cmd = (0, FORWARD, 0, FORWARD)
            if abs(state.v_left) + abs(state.v_right) < 0.005:
                if target == len(points) - 1:
                    return DriveResult(True, False, t, contacts.touches,
                                       [(x, y) for _, x, y in contacts.touch_points], path, state)
                prev, target, mode = (wx, wy), target + 1, "turn"
        state = robot.step(state, *cmd, dt=DT, p=p)
        state, touched = push_out(state, walls, p)
        contacts.update(t, state, touched)
        if step % 10 == 0:
            path.append((state.x, state.y))
        step += 1
        t = step * DT
    return DriveResult(False, contacts.stuck, t, contacts.touches,
                       [(x, y) for _, x, y in contacts.touch_points], path, state)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--cols", type=int, default=6)
    ap.add_argument("--rows", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default=None, help="SVG file (default runs/drive_<seed>.svg)")
    args = ap.parse_args()
    maze = mz.generate(args.cols, args.rows, seed=args.seed)
    result = drive(maze)
    out = args.out or os.path.join("runs", f"drive_{args.seed}.svg")
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    title = (f"seed {args.seed}, corridors {maze.cell * 100:.1f} cm: "
             f"{'reached the goal' if result.reached else 'stuck' if result.stuck else 'timed out'} "
             f"in {result.time:.1f} s, {result.touches} touches")
    plot.save(out, maze, path=result.path, touches=result.touch_points,
              robots=[start_pose(maze), result.end], title=title)
    print(f"{title}\n{out}")


if __name__ == "__main__":
    main()
