"""Replay one run with graphics: the maze, the robot, its IR rays, its path,
the wall touches and what the firmware is doing.

    uv run python -m experiments.view                          # track:demo, the firmware
    uv run python -m experiments.view val:1050 --profile demon --start lift
    uv run python -m experiments.view track:demo --start lift --speed 4 \
        --compare firmware runs/ppo/best_demon.zip
    uv run python -m experiments.view track:demo --start lift --speed 4 --save docs/images/run.gif

The maze is named as everywhere (mazesim/mazes.py): test:N, val:N or
track:NAME, so a run from a batch or a validation is shown exactly as it
ran there, size and robot included. --measured drives the robot as
measured instead.

--compare shows runs side by side on one clock, each from its own start
(with --start lift their ways back line up): 'firmware', a model (.zip),
'constant:SPEED,STEER' (a fixed correction to the PID; 'constant:0,0' is the
PID's own) or a run saved by experiments/test_track.py, replayed as it was
even if the simulator has changed since. --policy is a single one of
these. A policy needs the gym extra, a .zip the rl extra; the caption says
who drives at each step.

A run is fully decided by its maze and run profile, so nothing needs to be
saved to watch one again: the viewer reruns it with the trace on. In the
window, space pauses and the right arrow steps one frame while paused.

Needs the viz extra (`uv sync --extra viz`); the simulator core does not.
"""
from __future__ import annotations

import argparse
import math
import os
import shutil
import subprocess

from experiments.batch import PROFILES
from mazesim import firmware as fw
from mazesim import maze as mz
from mazesim import mazes, sim
from mazesim.params import G05, RobotParams
from mazesim.raw import RawSensors
from mazesim.sensors import SHORT

FPS = 20                     # frames per second shown or saved (--fps)
FLOOR = "#f3efe6"
SOLID = "#d8d0bf"            # cells no corridor uses
WALL = "#8b6a45"             # cardboard
TRAIL = "#1565c0"            # searching
RETURN = "#c62828"           # the timed way back
TOUCH = "#f57c00"
RAY = "#2e7d32"
THEMES = {"light": ("white", "black"),          # background, titles and captions
          "dark": ("#0d1117", "#e6edf3")}       # GitHub's dark page, so a README shows no box
INK = THEMES["light"][1]


def robot_sprite(p: RobotParams = G05):
    """The robot seen from above, as on the photo (docs/images/robot.png), in
    its own frame (metres, x forward, y left, the centre at 0): a list of
    (x0, y0, x1, y1, colour, rounded). Outer sizes and the sensors' places are
    the measured ones; the rest is drawn to look like it."""
    half, front, rear = p.width / 2, p.body_front, -p.rear_reach
    wheel_w, wheel_l = 0.035, 0.075
    parts = []
    for x0 in (rear + 0.005, front - 0.005 - wheel_l):                   # four foam wheels
        for side in (1, -1):
            y0, y1 = sorted((side * half, side * (half - wheel_w)))
            parts.append((x0, y0, x0 + wheel_l, y1, "#1c1c1c", True))
    parts.append((rear, -half + wheel_w, front, half - wheel_w, "#101010", False))   # chassis
    parts.append((rear + 0.02, -0.068, front - 0.025, 0.068, "#2a2a2a", True))      # upper decks
    tape_x = p.tape_sensor_ahead
    parts.append((tape_x - 0.012, -p.tape_sensor_width / 2, tape_x + 0.012,      # tape sensor board
                  p.tape_sensor_width / 2, "#2e7d32", False))
    prong = 0.012
    for side in (1, -1):                                                         # red fork
        y_out = side * p.fork_width / 2
        y0, y1 = sorted((y_out, y_out - side * prong))
        parts.append((front, y0, p.front_reach, y1, "#e53935", False))
    parts.append((front - 0.03, -0.03, front + 0.008, 0.03, "#e53935", True))     # servo bracket
    parts.append((front - 0.045, -0.02, front - 0.03, 0.02, "#fbc02d", False))   # yellow mount
    fx = p.front_sensor_ahead
    so = p.side_sensor_out
    parts.append((fx - 0.03, -so, fx, so, "#8bc34a", True))                      # green sensor frame
    parts.append((-0.012, -so - 0.004, 0.012, so + 0.004, "#8bc34a", True))
    parts.append((-0.012, -0.012, fx - 0.03, 0.012, "#8bc34a", False))
    a = p.front_sensors_apart / 2
    for y in (a, -a):                                                            # IR sensors
        parts.append((fx - 0.012, y - 0.02, fx + 0.002, y + 0.02, "#111111", True))
    for side in (1, -1):
        y0, y1 = sorted((side * (so + 0.002), side * (so - 0.012)))
        parts.append((-0.02, y0, 0.02, y1, "#111111", True))
    rx = -p.rear_sensor_behind
    parts.append((rx, -0.02, rx + 0.012, 0.02, "#111111", True))
    return parts


def rays(sensors: RawSensors, state, p: RobotParams = G05):
    """Each IR sensor's ray: ((x0, y0), (x1, y1), seen). Seen rays end at the
    wall; the others (no wall within the sensor's range, or one too askew)
    are drawn to the end of the range."""
    out = []
    c, s = math.cos(state.theta), math.sin(state.theta)
    for sensor in sensors.ir:
        x0 = state.x + sensor.x * c - sensor.y * s
        y0 = state.y + sensor.x * s + sensor.y * c
        d = sensors.distance(sensor, state)
        limit = (p.ir_short_range if sensor.kind == SHORT else p.ir_long_range)[1]
        seen = d is not None and d <= limit
        reach = d if seen else limit
        a = state.theta + sensor.angle
        out.append(((x0, y0), (x0 + reach * math.cos(a), y0 + reach * math.sin(a)), seen))
    return out


def object_at(maze: mz.Maze, frame: sim.Frame, carried: bool, p: RobotParams = G05):
    """Where the object is: on its table, or on the fork once lifted."""
    if not carried:
        return maze.object_position()
    mid = (p.body_front + p.front_reach) / 2
    st = frame.state
    return st.x + mid * math.cos(st.theta), st.y + mid * math.sin(st.theta)


def caption(frame: sim.Frame, result: sim.RunResult, t_lift: float | None) -> str:
    def cm(v):
        return "-" if v == fw.DIST_NONE else f"{v}"
    tel, out = frame.telemetry, frame.out
    t = frame.t - result.start_time
    clock = f"   timed {frame.t - t_lift:5.1f} s" if t_lift is not None and frame.t >= t_lift else ""
    phase = fw.PHASE_NAMES[out.phase] if out.phase < len(fw.PHASE_NAMES) else str(out.phase)
    state = fw.STATE_NAMES[out.state] if out.state < len(fw.STATE_NAMES) else str(out.state)
    sign = {fw.DIR_FORWARD: "", fw.DIR_BACKWARD: "-"}
    driver = "   [policy]" if out.policy else ""
    return (f"{t:5.1f} s{clock}   {phase}: {state}{driver}\n"
            f"PWM L {sign[out.left_dir]}{out.left_pwm}  R {sign[out.right_dir]}{out.right_pwm}   "
            f"IR L {cm(tel.left)}  R {cm(tel.right)}  F {cm(tel.front)} cm\n"
            f"touches {frame.touches}   route {frame.route or '-'}")


def outcome_line(result: sim.RunResult) -> str:
    if result.score is not None:
        return (f"{result.outcome}: score {result.score:.2f} s "
                f"(timed {result.timed:.2f} s + {result.touches} x 5 s)")
    return f"{result.outcome} after {result.time:.1f} s, {result.touches} touches"


def first_frame(result: sim.RunResult, start: str) -> int:
    """Index of the frame to start at: 'lift', or seconds after Start."""
    if start == "lift":
        return next((i for i, f in enumerate(result.trace) if f.out.lifted), 0)
    t = result.start_time + float(start)
    return next((i for i, f in enumerate(result.trace) if f.t >= t), 0)


class Panel:
    """One run drawn in one axes: the maze, the robot, its rays, its path."""

    def __init__(self, ax, maze: mz.Maze, result: sim.RunResult, title: str, start: int,
                 p: RobotParams = G05, ink: str = INK):
        from matplotlib.patches import FancyBboxPatch, Rectangle

        self.ax, self.maze, self.result, self.p = ax, maze, result, p
        self.sensors = RawSensors(maze, p)
        self.frames, self.start = result.trace, start
        self.t_lift = next((f.t for f in self.frames if f.out.lifted), None)
        self.carried = result.outcome not in (sim.MISSED,)

        segs = maze.wall_segments()
        xs = [x for s in segs for x, _ in s]
        ys = [y for s in segs for _, y in s]
        ax.set_aspect("equal")
        ax.set_xlim(min(xs) - 0.05, max(xs) + 0.05)
        ax.set_ylim(min(ys) - 0.05, max(ys) + 0.05)
        ax.axis("off")
        ax.set_title(title, fontsize=14, fontweight="bold", color=ink)
        w = maze.cell
        ax.add_patch(Rectangle((0, 0), maze.cols * w, maze.rows * w, color=FLOOR, zorder=0))
        (ec, _), stub = maze.entrance, mz.ENTRANCE_STUB                    # outside the entrance
        ax.add_patch(Rectangle((ec * w, -stub), w, stub, color=FLOOR, zorder=0))
        for (c, r), dirs in maze.open.items():
            if not dirs:
                ax.add_patch(Rectangle((c * w, r * w), w, w, color=SOLID, zorder=0.5))
        for x0, y0, x1, y1 in maze.tape():
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="black", zorder=1))
        for (ax0, ay0), (bx, by) in segs:
            ax.plot([ax0, bx], [ay0, by], color=WALL, linewidth=4, solid_capstyle="projecting",
                    zorder=2)

        half = mz.OBJECT_SIZE / 2
        self.obj = Rectangle((0, 0), 2 * half, 2 * half, facecolor="white", edgecolor="#333",
                             linewidth=1.2, zorder=6)
        ax.add_patch(self.obj)
        self.trail, = ax.plot([], [], color=TRAIL, linewidth=1.4, alpha=0.55, zorder=3)
        self.back, = ax.plot([], [], color=RETURN, linewidth=1.4, alpha=0.6, zorder=3)
        self.parts = []
        for x0, y0, x1, y1, colour, rounded in robot_sprite(p):
            style = "round,pad=0,rounding_size=0.006" if rounded else "square,pad=0"
            part = FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle=style, facecolor=colour,
                                  edgecolor="none", zorder=4 + len(self.parts) * 0.01)
            ax.add_patch(part)
            self.parts.append(part)
        self.rays = [ax.plot([], [], color=RAY, linewidth=1, zorder=3)[0] for _ in self.sensors.ir]
        self.hits = ax.scatter([], [], s=90, facecolors="none", edgecolors=TOUCH, linewidths=2,
                               zorder=6)
        box = ax.get_position()
        self.text = ax.figure.text(box.x0, 0.02, "", family="monospace", fontsize=9, va="bottom",
                                     color=ink)

    def frame_at(self, k: int, stride: int) -> int:
        """The frame shown at tick k: stride frames a tick from the start,
        held on the last once the run is over."""
        return min(self.start + k * stride, len(self.frames) - 1)

    def draw(self, i: int):
        """Draws frame i of the trace."""
        frame = self.frames[i]
        st = frame.state
        upto = self.frames[: i + 1]
        lift = self.t_lift if self.t_lift is not None else math.inf
        search = [f.state for f in upto if f.t <= lift]
        back = [f.state for f in upto if f.t >= lift]
        self.trail.set_data([s.x for s in search], [s.y for s in search])
        self.back.set_data([s.x for s in back], [s.y for s in back])
        from matplotlib.transforms import Affine2D
        pose = Affine2D().rotate(st.theta).translate(st.x, st.y) + self.ax.transData
        for part in self.parts:
            part.set_transform(pose)
        for line, (a, b, seen) in zip(self.rays, rays(self.sensors, st, self.p), strict=True):
            line.set_data([a[0], b[0]], [a[1], b[1]])
            line.set_linestyle("-" if seen else ":")
            line.set_alpha(0.9 if seen else 0.35)
        carried = self.carried and self.t_lift is not None and frame.t >= self.t_lift
        ox, oy = object_at(self.maze, frame, carried, self.p)
        half = mz.OBJECT_SIZE / 2
        self.obj.set_xy((ox - half, oy - half))
        touched = [(x, y) for t, x, y in self.result.touch_points if t <= frame.t]
        self.hits.set_offsets(touched if touched else [[math.nan, math.nan]])
        text = caption(frame, self.result, self.t_lift)
        if i == len(self.frames) - 1:
            text += "\n" + outcome_line(self.result)
        self.text.set_text(text)
        return [self.trail, self.back, *self.parts, *self.rays, self.obj, self.hits, self.text]


class Viewer:
    """One run, or several side by side on one clock: each from its own
    start frame, so two runs' ways back line up with --start lift."""

    def __init__(self, maze: mz.Maze, results, titles, start=0, speed: float = 1.0,
                 p: RobotParams = G05, fps: int = FPS, theme: str = "light"):
        import matplotlib.pyplot as plt

        if isinstance(results, sim.RunResult):
            results, titles, start = [results], [titles], [start]
        starts = start if isinstance(start, list) else [start] * len(results)
        self.fps = fps
        self.stride = max(1, round(speed / (fps * fw.CTRL_PERIOD)))
        self.fig, axes = plt.subplots(1, len(results), figsize=(6.4 * len(results), 7.2),
                                      squeeze=False)
        background, ink = THEMES[theme]
        self.fig.patch.set_facecolor(background)
        self.fig.subplots_adjust(left=0.02, right=0.98, top=0.94, bottom=0.14, wspace=0.05)
        self.panels = [Panel(ax, maze, r, t, s, p, ink)
                       for ax, r, t, s in zip(axes[0], results, titles, starts, strict=True)]
        longest = max(len(pn.frames) - 1 - pn.start for pn in self.panels)
        ticks = -(-longest // self.stride) + 1                # the last tick shows every last frame
        self.index = list(range(ticks))
        self.paused, self.pos = False, 0
        self.fig.canvas.mpl_connect("key_press_event", self._key)

    def draw(self, k: int):
        """Draws tick k: each run's frame at that time."""
        return [a for pn in self.panels for a in pn.draw(pn.frame_at(k, self.stride))]

    def _frames(self):
        while self.pos < len(self.index):
            yield self.index[self.pos]
            if not self.paused:
                self.pos += 1

    def _key(self, event):
        if event.key == " ":
            self.paused = not self.paused
        elif event.key == "right" and self.paused:
            self.pos = min(self.pos + 1, len(self.index) - 1)

    def animation(self, repeat: bool = False, hold: float = 0.0):
        """hold: seconds the last frame stays before a saved file starts over."""
        from matplotlib.animation import FuncAnimation
        held = self.index + [self.index[-1]] * round(hold * self.fps)
        frames = self._frames() if not repeat else held
        return FuncAnimation(self.fig, self.draw, frames=frames, interval=1000 / self.fps, blit=False,
                             repeat=repeat, cache_frame_data=False,
                             save_count=None if repeat else len(self.index))

    def save(self, path: str, width: int | None = None, hold: float = 0.0):
        """Writes a .gif or .mp4, width pixels wide (default: the figure's own),
        the last frame held hold seconds."""
        from matplotlib.animation import FFMpegWriter, PillowWriter
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        writer = PillowWriter(fps=self.fps) if path.endswith(".gif") else FFMpegWriter(fps=self.fps)
        dpi = width / self.fig.get_figwidth() if width else None
        self.animation(repeat=True, hold=hold).save(path, writer=writer, dpi=dpi)
        if path.endswith(".gif"):
            shrink_gif(path)


def content_box(path: str, every: int = 10, pad: int = 8) -> tuple[int, int, int, int]:
    """The smallest box (left, top, right, bottom) holding everything not
    background (the colour of the top left pixel) in any of every-th frame
    of a GIF, pad pixels wider."""
    from PIL import Image, ImageChops, ImageSequence
    im = Image.open(path)
    box = None
    for k, frame in enumerate(ImageSequence.Iterator(im)):
        if k % every and k != im.n_frames - 1:
            continue
        rgb = frame.convert("RGB")
        b = ImageChops.difference(rgb, Image.new("RGB", rgb.size, rgb.getpixel((0, 0)))).getbbox()
        if b:
            box = b if box is None else (min(box[0], b[0]), min(box[1], b[1]),
                                         max(box[2], b[2]), max(box[3], b[3]))
    w, h = im.size
    box = box or (0, 0, w, h)
    return (max(0, box[0] - pad), max(0, box[1] - pad), min(w, box[2] + pad), min(h, box[3] + pad))


def shrink_gif(path: str) -> None:
    """Crops a GIF to its content and compresses it with gifsicle, if it is
    installed (brew install gifsicle); otherwise leaves it as it is."""
    if not shutil.which("gifsicle"):
        print("gifsicle not found: the GIF is neither cropped nor compressed")
        return
    left, top, right, bottom = content_box(path)
    subprocess.run(["gifsicle", "--batch", "-O3", "--lossy=80", "--colors", "64",
                    "--crop", f"{left},{top}-{right},{bottom}", path], check=True)


def driven(spec: str | None, attempt: mazes.Attempt, profile: int) -> tuple[sim.RunResult, str]:
    """A traced run and who drove it. spec: None or 'firmware' for the
    firmware alone, a trained model (.zip) or 'constant:SPEED,STEER', or a
    saved run (.json.gz, experiments/runfile.py) to replay as it was."""
    if spec and spec.endswith(".json.gz"):
        from experiments import runfile
        result, _, label = runfile.load(spec)
        return result, label
    a = attempt
    if not spec or spec == "firmware":
        return sim.run(a.maze, seed=a.seed, profile=profile, p=a.robot, trace=True), "firmware"
    from rl import env as rl_env  # the gym extra
    policy = rl_env.Driver(rl_env.load(spec), profile)
    result = sim.run(a.maze, seed=a.seed, profile=profile, p=a.robot, trace=True, policy=policy)
    return result, f"policy {os.path.basename(spec)}"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("maze", nargs="?", default="track:demo",
                    help="test:N, val:N or track:NAME (mazesim/mazes.py); default track:demo")
    ap.add_argument("--profile", choices=sorted(PROFILES), default="safe")
    ap.add_argument("--measured", action="store_true", help="the robot as measured, not drawn per seed")
    ap.add_argument("--size", help="the maze this size, e.g. 4x4, not drawn per seed")
    ap.add_argument("--start", default="0", help="seconds after Start, or 'lift'")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed, 1 = real time")
    ap.add_argument("--save", help="write a .gif or .mp4 instead of opening a window")
    ap.add_argument("--fps", type=int, default=FPS, help="frames per second; fewer make a smaller file")
    ap.add_argument("--width", type=int, help="width of a saved file in pixels")
    ap.add_argument("--hold", type=float, default=4.0,
                    help="seconds a saved file shows the result before it starts over")
    ap.add_argument("--theme", choices=sorted(THEMES), default="light",
                    help="dark: light text on GitHub's dark page colour")
    ap.add_argument("--titles", nargs="+", metavar="TITLE",
                    help="a title over each run in place of maze, profile and driver")
    ap.add_argument("--policy", help="a trained model (.zip) or 'constant:SPEED,STEER' "
                    "drives the corridors; default: the firmware alone")
    ap.add_argument("--compare", nargs="+", metavar="RUN",
                    help="runs side by side, each 'firmware', a model (.zip), 'constant:...' "
                    "or a saved run (.json.gz)")
    args = ap.parse_args(argv)

    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    try:
        attempt = mazes.get(args.maze, args.measured, args.size)
    except (ValueError, KeyError) as e:
        ap.error(str(e))
    maze, name = attempt.maze, args.maze
    profile = PROFILES[args.profile]
    specs = args.compare or [args.policy]
    runs = [driven(spec, attempt, profile) for spec in specs]
    results = [r for r, _ in runs]
    profile_name = {v: k for k, v in PROFILES.items()}
    titles = [f"{name}, {profile_name.get(r.profile, r.profile)}, {label}" for r, label in runs]
    if args.titles:
        if len(args.titles) != len(runs):
            ap.error(f"--titles needs {len(runs)} titles, one per run")
        titles = args.titles
    starts = [first_frame(r, args.start) for r in results]
    viewer = Viewer(maze, results, titles, starts, args.speed, fps=args.fps, theme=args.theme)
    if args.save:
        viewer.save(args.save, args.width, args.hold)
        for (r, label) in runs:
            print(f"{label}: {outcome_line(r)}")
        print(f"written to {args.save}")
    else:
        anim = viewer.animation()  # noqa: F841  (kept alive while the window is open)
        plt.show()


if __name__ == "__main__":
    main()
