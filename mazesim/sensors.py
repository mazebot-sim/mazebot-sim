"""The robot's sensors as Sensormodul reports them: the five IR distances in
metres (None for "no wall") and the gyro's heading.

Until the firmware is in the loop (docs/decisions.md 2026-12-12) the
simulator gives finished distances, what the telemetry carries, instead of
the ADC values DESIGN.md plans for. Each IR sensor:

- casts a ray from its face (positions from params.py) to the nearest wall;
- measures once per its own period (16 ms short range, 38 ms long range),
  the sensors out of step with each other;
- adds noise that grows with the square of the distance (params.ir_noise_v);
- reports "no wall" (None) beyond its range and its nearest distance below it;
- is reported sensor_lag late, which stands for Sensormodul's moving
  average, the forwarding and the confirmation ticks together.

The gyro gives the heading since the start, as the firmware integrates it
after calibrating the bias standing still: true heading times gyro_scale,
plus a drift of gyro_drift_dps and a little noise.
"""
from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass

from .geometry import ray_distance
from .params import G05, RobotParams
from .robot import RobotState

SHORT, LONG = "short", "long"


@dataclass(frozen=True)
class IrSensor:
    name: str
    x: float            # face, from the chassis centre: forward
    y: float            # left
    angle: float        # radians, 0 = straight ahead, counter-clockwise
    kind: str           # SHORT (GP2Y0A41SK0F) or LONG (GP2Y0A02YK0F)


def ir_sensors(p: RobotParams = G05):
    """The five IR sensors, in the order of Readings."""
    half = p.front_sensors_apart / 2
    return (
        IrSensor("left", 0.0, p.side_sensor_out, math.pi / 2, SHORT),
        IrSensor("right", 0.0, -p.side_sensor_out, -math.pi / 2, SHORT),
        IrSensor("front_left", p.front_sensor_ahead, half, 0.0, SHORT),
        IrSensor("front_right", p.front_sensor_ahead, -half, 0.0, LONG),
        IrSensor("rear", -p.rear_sensor_behind, 0.0, math.pi, SHORT),
    )


@dataclass(frozen=True)
class Readings:
    left: float | None          # metres, None = no wall in range
    right: float | None
    front_left: float | None
    front_right: float | None
    rear: float | None
    heading: float              # radians since the start, counter-clockwise


class Sensors:
    """Call read(t, state) every simulation step, t in seconds rising."""

    def __init__(self, maze, p: RobotParams = G05, seed: int | None = None):
        self.p = p
        self.walls = maze.wall_segments()
        self.rng = random.Random(seed)
        self.ir = ir_sensors(p)
        self._next = {}                                       # time of each sensor's next measurement
        self._history = {s.name: deque() for s in self.ir}   # (t, reading)
        self._start = None                                    # (t, theta) of the first read

    def _period(self, s):
        return self.p.ir_short_period if s.kind == SHORT else self.p.ir_long_period

    def measure(self, s: IrSensor, state: RobotState):
        """One measurement now, without the lag: metres, or None."""
        p = self.p
        lo, hi = p.ir_short_range if s.kind == SHORT else p.ir_long_range
        k = p.ir_short_k if s.kind == SHORT else p.ir_long_k
        c, sn = math.cos(state.theta), math.sin(state.theta)
        origin = (state.x + s.x * c - s.y * sn, state.y + s.x * sn + s.y * c)
        d = ray_distance(origin, state.theta + s.angle, self.walls, max_range=hi * 1.2)
        if d is None:
            return None
        d += self.rng.gauss(0.0, p.ir_noise_v * d * d / k)
        if d > hi:
            return None
        return max(lo, d)

    def read(self, t: float, state: RobotState) -> Readings:
        if self._start is None:      # the first read: every sensor has measured once
            self._start = (t, state.theta)
            for s in self.ir:
                self._history[s.name].append((t, self.measure(s, state)))
                self._next[s.name] = t + self.rng.uniform(0, self._period(s))   # out of step
        values = []
        for s in self.ir:
            history = self._history[s.name]
            while self._next[s.name] <= t:
                history.append((t, self.measure(s, state)))
                self._next[s.name] += self._period(s)
            # The newest measurement at least sensor_lag old; the oldest one
            # until there is such a measurement.
            seen = t - self.p.sensor_lag
            while len(history) > 1 and history[1][0] <= seen:
                history.popleft()
            values.append(history[0][1] if history else None)
        return Readings(*values, heading=self._heading(t, state))

    def _heading(self, t, state):
        p = self.p
        t0, theta0 = self._start
        drift = math.radians(p.gyro_drift_dps) * (t - t0)
        noise = self.rng.gauss(0.0, math.radians(p.gyro_noise_deg))
        return p.gyro_scale * (state.theta - theta0) + drift + noise
