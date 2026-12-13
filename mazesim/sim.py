"""One run: the robot's real firmware drives the simulated robot through a
maze, from Start until it is out past the finish line with the object, or
fails.

An integer clock in 5 ms steps (docs/DESIGN.md, Timing):

    every 5 ms    motion model and wall contact; each IR sensor measures at
                  its own period (mazesim/raw.py)
    every 20 ms   Sensormodul's tick: raw readings in, telemetry out
    every 20 ms   the Pi forwards the latest telemetry to Styrmodul
    every 25 ms   Styrmodul's state_machine_step(): new motor commands

The three boards start at random offsets from each other (from the seed).
The robot stands still for 2 s after power-on while Sensormodul measures the
gyro's bias, then Start is pressed.

The score follows the competition [4.2-4.5, 5.4]: the time from the lift
until the whole robot is past the finish line, plus 5 s for every wall touch
over the whole attempt, which may take at most 10 minutes.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import NamedTuple

from . import firmware as fw
from . import maze as mz
from . import robot
from .params import G05, RobotParams
from .raw import CALIBRATION_TIME, RawSensors
from .robot import RobotState, outline
from .walls import Contacts, WallIndex, push_out

DT_MS = 5
START_AT = CALIBRATION_TIME + 0.1   # s after power-on: the gyro is calibrated
MAX_ATTEMPT = 600.0                 # s from Start [4.5]
TOUCH_PENALTY = 5.0                 # s per wall touch [5.4]
SETTLE_AFTER_DONE = 2.0             # s: the firmware says done; let the robot roll to a stop
FORK_LIFTED_US = 1500               # servo pulse above this: the fork is up

FINISHED, SHORT, STUCK, LOST, MISSED, DROPPED, TIMEOUT = (
    "finished", "short", "stuck", "lost", "missed", "dropped", "timeout")


class Frame(NamedTuple):
    """One Styrmodul step of a traced run."""
    t: float                        # s since power-on
    state: RobotState               # where the robot is
    telemetry: fw.Telemetry         # what the firmware last got
    out: fw.Outputs                 # what it commanded
    route: str                      # its route so far (Firmware.route())
    touches: int                    # wall touches counted so far


@dataclass
class RunResult:
    outcome: str                    # FINISHED, or why not
    score: float | None             # timed + TOUCH_PENALTY * touches, only when finished
    timed: float | None             # s from the lift until wholly past the line
    search_time: float | None       # s from Start to the lift
    time: float                     # s from Start to the end of the run
    touches_search: int
    touches_return: int
    profile: int
    seed: int
    trace: list = field(default_factory=list)   # Frame per Styrmodul step, when asked for
    touch_points: list = field(default_factory=list)   # (t, x, y) of each touch
    start_time: float = START_AT    # s after power-on when Start was pressed

    @property
    def touches(self):
        return self.touches_search + self.touches_return


def start_pose(maze: mz.Maze, p: RobotParams = G05) -> RobotState:
    """Wholly behind the start line, centred, pointing straight in [4.1]."""
    ux, uy = mz.STEP[maze.entrance_dir]                  # out of the maze
    c, r = maze.entrance
    mx, my = (c + 0.5 + ux / 2) * maze.cell, (r + 0.5 + uy / 2) * maze.cell
    back = p.front_reach + 0.01
    return RobotState(x=mx + ux * back, y=my + uy * back, theta=math.atan2(-uy, -ux))


def _past_line(maze: mz.Maze, state: RobotState, p: RobotParams) -> bool:
    """The whole robot is outside the maze, past the start/finish line [4.4]."""
    ux, uy = mz.STEP[maze.entrance_dir]
    c, r = maze.entrance
    mx, my = (c + 0.5 + ux / 2) * maze.cell, (r + 0.5 + uy / 2) * maze.cell
    return all((x - mx) * ux + (y - my) * uy > 0 for poly in outline(state, p) for x, y in poly)


def _object_on_fork(maze: mz.Maze, state: RobotState, p: RobotParams) -> bool:
    """The fork reaches under the object: the fork's rectangle overlaps the
    object's footprint."""
    ox, oy = maze.object_position()
    c, s = math.cos(state.theta), math.sin(state.theta)
    dx, dy = ox - state.x, oy - state.y
    ahead, left = dx * c + dy * s, -dx * s + dy * c     # object centre in the robot's frame
    half = mz.OBJECT_SIZE / 2
    return (ahead + half > p.body_front and ahead - half < p.front_reach
            and abs(left) - half < p.fork_width / 2)


class Decision(NamedTuple):
    """A Styrmodul step where a policy drives the corridor: what it can see,
    and what a reward needs."""
    t: float                        # s since power-on
    telemetry: fw.Telemetry         # what the firmware last got
    obs: fw.PolicyObs               # the firmware's side: heading error, route, PWM
    features: tuple                 # the policy's observation, Q12, as Styrmodul computes it
    touches: int                    # wall touches counted so far
    t_lift: float | None            # when the object was lifted: the timed way back


def run(maze: mz.Maze, seed: int = 0, profile: int = fw.PROFILE_SAFE, speed: int = 90,
        p: RobotParams = G05, trace: bool = False, max_attempt: float = MAX_ATTEMPT,
        policy=None, net=None) -> RunResult:
    """One attempt. policy: called with a Decision at every Styrmodul step
    that drives a corridor, returns speed and steer corrections to the PID's
    PWM (Q12, rl/env.py to_q12()) or None for the PID's own; None: the firmware alone. net: the integer
    network's weights (rl/export.py) drive the corridors in C instead, as on
    the robot."""
    if policy is not None and net is not None:
        raise ValueError("a policy or a net, not both")
    steps = attempt(maze, seed, profile, speed, p, trace, max_attempt, policy is not None, net)
    try:
        decision = next(steps)
        while True:
            decision = steps.send(policy(decision))
    except StopIteration as done:
        return done.value


def attempt(maze: mz.Maze, seed: int = 0, profile: int = fw.PROFILE_SAFE, speed: int = 90,
            p: RobotParams = G05, trace: bool = False, max_attempt: float = MAX_ATTEMPT,
            ask: bool = False, net=None):
    """run() as a generator, for a caller that cannot be called back (a
    Gymnasium environment): with ask, yields a Decision at every corridor
    step and takes the action (Q12, or None) through send(); returns the RunResult."""
    firmware = fw.Firmware()
    if net is not None:
        firmware.set_net(fw.net_array(net))
    try:
        return (yield from _attempt(firmware, maze, seed, profile, speed, p, trace, max_attempt, ask,
                                    net is not None))
    finally:
        firmware.close()


def _attempt(firmware, maze, seed, profile, speed, p, trace, max_attempt, ask, net):
    rng = random.Random(seed)
    sensors = RawSensors(maze, p, rng)
    walls, contacts = WallIndex(maze), Contacts()
    state = start_pose(maze, p)
    # The boards' clocks, offset from each other, in 5 ms steps.
    sens_off, pi_off, ctrl_off = rng.randrange(4), rng.randrange(4), rng.randrange(5)
    start_step = round(START_AT * 1000 / DT_MS)
    end_step = start_step + round(max_attempt * 1000 / DT_MS)

    motors = (0, fw.DIR_FORWARD, 0, fw.DIR_FORWARD)
    started = carrying = False
    t_lift = t_done = None
    touches_at_lift = 0
    outcome, t_end = TIMEOUT, None
    rows = []

    for step in range(end_step):
        t = step * DT_MS / 1000
        if step == start_step:
            firmware.start(speed, profile)
            started = True

        if step % 5 == ctrl_off:                         # Styrmodul, 25 ms
            action = None
            if ask and started:
                obs = firmware.policy_obs()
                if obs.corridor:
                    action = yield Decision(t, firmware.telemetry(), obs, firmware.policy_features(),
                                            contacts.touches, t_lift)
            out = firmware.step(action, net=net and started)
            motors = out.motors
            if trace:
                rows.append(Frame(t, state, firmware.telemetry(), out, firmware.route(),
                                  contacts.touches))
            if started:
                if out.lifted and t_lift is None:
                    t_lift = t
                    touches_at_lift = contacts.touches
                    carrying = _object_on_fork(maze, state, p)
                    if not carrying:
                        outcome, t_end = MISSED, t
                        break
                if carrying and out.fork_us < FORK_LIFTED_US:
                    outcome, t_end = DROPPED, t
                    break
                if out.phase in (fw.PHASE_STOPPED, fw.PHASE_EMERGENCY):
                    outcome, t_end = LOST, t
                    break
                if out.phase == fw.PHASE_DONE and t_done is None:
                    t_done = t

        state = robot.step(state, *motors, dt=DT_MS / 1000, p=p)
        state, touched = push_out(state, walls, p)
        if started:
            contacts.update(t, state, touched)
            if contacts.stuck:
                outcome, t_end = STUCK, t
                break
        if carrying and _past_line(maze, state, p):
            outcome, t_end = FINISHED, t
            break
        if t_done is not None and t - t_done >= SETTLE_AFTER_DONE:
            outcome, t_end = SHORT, t                    # stopped before wholly past the line
            break

        sensors.update_ir(t, state)
        if step % 4 == sens_off:                         # Sensormodul, 20 ms
            firmware.sens_step(*sensors.read(t, state))
        if step % 4 == pi_off:                           # the Pi, 20 ms
            firmware.forward()

    t_end = t_end if t_end is not None else end_step * DT_MS / 1000
    timed = t_end - t_lift if outcome == FINISHED else None
    result = RunResult(
        outcome=outcome,
        score=timed + TOUCH_PENALTY * contacts.touches if timed is not None else None,
        timed=timed,
        search_time=t_lift - START_AT if t_lift is not None else None,
        time=t_end - START_AT,
        touches_search=touches_at_lift if t_lift is not None else contacts.touches,
        touches_return=contacts.touches - touches_at_lift if t_lift is not None else 0,
        profile=profile,
        seed=seed,
        trace=rows,
        touch_points=list(contacts.touch_points),
    )
    return result
