"""What the robot's hardware hands Sensormodul: the IR sensors' ADC values,
the gyro's raw rate and the tape detectors' readings. The firmware in the
loop (mazesim/firmware.py) turns them into centimetres, a heading and a tape
offset with Sensormodul's own code, so its filtering, its linearisation
(the two front sensors merged in linearise_front()), whole centimetres and
the lag all come from the robot's code.

- IR: a ray from each sensor's face (sensors.ir_sensors) to the nearest
  wall; the distance becomes an ADC value through Sensormodul's calibration
  table read backwards, plus voltage noise. Closer than the table, the
  output folds back (a too-close wall reads farther away); beyond it, the
  output falls as 1/distance. A wall hit more askew than ir_lost_angle_deg
  returns too little light and reads as nothing. Each sensor measures at its
  own period and holds the value in between.
- Gyro: the mean turn rate since the last reading, in raw steps, times
  gyro_scale, plus a zero-rate bias. The bias Sensormodul measures in its
  first 2 s is off by the measured drift afterwards.
- Tape: 11 detectors across the tape sensor; high over tape, low elsewhere.
"""
from __future__ import annotations

import math
import os
import random
import re
from itertools import pairwise

from .geometry import incidence, ray_hit
from .params import G05, RobotParams
from .robot import RobotState
from .sensors import SHORT, ir_sensors

VENDOR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      "firmware", "vendor", "sensormodul", "linearise.c")
ADC_MAX = 1023
ADC_PER_VOLT = 1024 / 5.0          # 10 bits, 5 V reference (linearise.c)
CALIBRATION_TIME = 2.0             # s: Sensormodul's ANGLE_BIAS_SAMPLES at 50 Hz


def _table(name):
    """(cm, adc) points of one of Sensormodul's calibration tables, rising cm."""
    with open(VENDOR, encoding="utf-8") as f:
        text = f.read()
    body = re.search(name + r"\[\]\s*=\s*\{(.*?)\};", text, re.DOTALL).group(1)
    pts = [(int(cm), int(adc)) for adc, cm in re.findall(r"\{\s*(\d+)u,\s*(\d+)u\s*\}", body)]
    return sorted(pts)


SHORT_TABLE = _table("CAL_GP2Y0A41SK")
LONG_TABLE = _table("CAL_GP2Y0A02YK")


def ir_adc_mean(kind: str, d: float | None, p: RobotParams = G05) -> float:
    """The noise-free ADC value for a wall d metres from the sensor's face
    (None: nothing in range)."""
    if d is None:
        return p.ir_floor_adc
    table = SHORT_TABLE if kind == SHORT else LONG_TABLE
    peak_m, peak_adc = p.ir_short_peak if kind == SHORT else p.ir_long_peak
    cm = d * 100
    (c0, a0), (cn, an) = table[0], table[-1]
    if cm >= cn:                                   # beyond the table: 1/d
        return max(p.ir_floor_adc, an * cn / cm)
    if cm >= c0:                                   # inside: linear between points
        for (ca, aa), (cb, ab) in pairwise(table):
            if ca <= cm <= cb:
                return aa + (ab - aa) * (cm - ca) / (cb - ca)
    peak_cm = peak_m * 100
    if cm >= peak_cm:                              # between the peak and the table
        return peak_adc + (a0 - peak_adc) * (cm - peak_cm) / (c0 - peak_cm)
    zero = peak_adc * p.ir_fold_zero               # folding back towards 0 cm
    return zero + (peak_adc - zero) * cm / peak_cm


class RawSensors:
    """Call read(t, state) at Sensormodul's 20 ms tick, t rising."""

    def __init__(self, maze, p: RobotParams = G05, rng: random.Random | None = None):
        self.p = p
        self.maze = maze
        self.walls = maze.wall_segments()
        self.tape = maze.tape()
        self.rng = rng or random.Random()
        # In Sensormodul's order: right, left, front-left, front-right, rear.
        by_name = {s.name: s for s in ir_sensors(p)}
        self.ir = [by_name[n] for n in ("right", "left", "front_left", "front_right", "rear")]
        self.periods = [p.ir_short_period if s.kind == SHORT else p.ir_long_period for s in self.ir]
        self.next = [self.rng.uniform(0, per) for per in self.periods]   # out of step
        self.held = [p.ir_floor_adc] * len(self.ir)
        self.bias = self.rng.uniform(-p.gyro_bias_lsb, p.gyro_bias_lsb)
        self.last = None                           # (t, theta) of the previous read
        half = p.tape_sensor_width / 2
        n = p.tape_detectors
        # Detector 0 on the left, as tape.c counts (-50 left .. +50 right).
        self.tape_y = [half - i * p.tape_sensor_width / (n - 1) for i in range(n)]

    def distance(self, s, state: RobotState):
        """Metres from a sensor's face to the wall it sees, or None."""
        c, sn = math.cos(state.theta), math.sin(state.theta)
        origin = (state.x + s.x * c - s.y * sn, state.y + s.x * sn + s.y * c)
        angle = state.theta + s.angle
        hit = ray_hit(origin, angle, self.walls, max_range=2.0)
        if hit is None or incidence(angle, hit[1]) > math.radians(self.p.ir_lost_angle_deg):
            return None
        return hit[0]

    def _adc(self, s, state):
        mean = ir_adc_mean(s.kind, self.distance(s, state), self.p)
        noisy = mean + self.rng.gauss(0.0, self.p.ir_noise_v * ADC_PER_VOLT)
        return max(0, min(ADC_MAX, round(noisy)))

    def _gyro(self, t, state):
        p = self.p
        if self.last is None:
            rate = 0.0
        else:
            dt = t - self.last[0]
            rate = math.degrees(state.theta - self.last[1]) / dt if dt > 0 else 0.0
        self.last = (t, state.theta)
        bias = self.bias + (p.gyro_drift_dps / p.gyro_lsb_dps if t >= CALIBRATION_TIME else 0.0)
        raw = p.gyro_scale * rate / p.gyro_lsb_dps + bias + self.rng.gauss(0.0, p.gyro_rate_noise_lsb)
        return max(-32768, min(32767, round(raw)))

    def _tape(self, state):
        p = self.p
        c, sn = math.cos(state.theta), math.sin(state.theta)
        out = []
        for y in self.tape_y:
            px = state.x + p.tape_sensor_ahead * c - y * sn
            py = state.y + p.tape_sensor_ahead * sn + y * c
            on = any(x0 <= px <= x1 and y0 <= py <= y1 for x0, y0, x1, y1 in self.tape)
            level = p.tape_high if on else p.tape_low
            out.append(max(0, min(ADC_MAX, round(level + self.rng.gauss(0.0, p.tape_noise)))))
        return out

    def update_ir(self, t, state: RobotState):
        """Each IR sensor measures when its period comes round; call every
        simulation step."""
        for i, s in enumerate(self.ir):
            if t >= self.next[i]:
                self.held[i] = self._adc(s, state)
                self.next[i] += self.periods[i]

    def read(self, t, state: RobotState):
        """Sensormodul's 20 ms tick: (ir_adc in its order, gyro raw, tape raw)."""
        return tuple(self.held), self._gyro(t, state), self._tape(state)
