"""The robot's real firmware (firmware/vendor/), run through firmware/sim_api.c.

One Firmware object is one robot: its Sensormodul, the Pi's forwarding and
its Styrmodul. The simulator calls, on its own clock:

    sens_step(ir_adc, gyro_raw, tape_raw)   every 20 ms (Sensormodul)
    forward()                               every 20 ms (the Pi)
    step() -> Outputs                       every 25 ms (Styrmodul)

A learned policy (rl/) can drive the corridors in place of the PID:
policy_obs() says whether the latest step was corridor driving,
policy_features() is the observation it is shown (computed in C,
firmware/policy/policy.c, as the robot would), and step(policy=(speed,
steer)) applies its action, Q12 corrections, to the PID's PWM when the step
ends in corridor driving (firmware/sim_api.c). With set_net() and step(net=True) the integer network
in C drives instead, as it would on Styrmodul.

The library is built with `make -C firmware` the first time it is needed,
and again whenever the C code changes.
"""
from __future__ import annotations

import ctypes
import fcntl
import os
import platform
import subprocess
from dataclasses import dataclass

FIRMWARE_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "firmware")
LIBRARY = os.path.join(FIRMWARE_DIR, "build",
                       "libmazefw." + ("dylib" if platform.system() == "Darwin" else "so"))

# protocol.h and the vendored headers
RIGHT, LEFT, FRONT_LEFT, FRONT_RIGHT, REAR = range(5)     # ir_sensor_t: the order of ir_adc
IR_COUNT, TAPE_COUNT = 5, 11
DIST_NONE = 0xFF                                         # PROTO_DIST_NONE: no wall in range
TAPE_GOAL = 127                                          # PROTO_TAPE_GOAL
DIR_BACKWARD, DIR_FORWARD = 0, 1
PROFILE_SAFE, PROFILE_DEMON, PROFILE_SUPER_DEMON = 0, 1, 2
PHASE_IDLE, PHASE_SEARCH, PHASE_GOAL, PHASE_RETURN, PHASE_DONE, PHASE_STOPPED, \
    PHASE_MANUAL, PHASE_EMERGENCY = range(8)
PHASE_NAMES = ("idle", "search", "goal", "return", "done", "stopped", "manual", "emergency")
STATE_NAMES = ("stopped", "manual", "corridor", "turn left", "turn right", "rotate 180", "grip",
               "at wall", "to opening", "to exit", "back off goal", "back to node", "emergency")
SENS_PERIOD, PI_PERIOD, CTRL_PERIOD = 0.020, 0.020, 0.025  # seconds
GRIPPER_LOWERED_US, GRIPPER_RAISED_US = 1000, 2000      # gripper.h
ROUTE_MAX = 64                                           # route.h
ROUTE_MOVES = "SRBL"                                     # route_move_t: straight, right, back, left
# policy/policy.h
POLICY_ONE = 4096                                        # 1.0 in Q12
POLICY_OBS, POLICY_H1, POLICY_H2, POLICY_ACT = 17, 32, 32, 2

_lib = None


def _load():
    global _lib
    if _lib is None:
        # The firmware's #defines can be changed for an experiment with
        # MAZEFW_DEFS="-DSM_APPROACH_CM=55u ..."; without it, its own values.
        # One build at a time: training's and batch's worker processes all
        # load the library at once, and parallel makes undid each other's
        # patched copy of the firmware (build/src).
        os.makedirs(os.path.join(FIRMWARE_DIR, "build"), exist_ok=True)
        with open(os.path.join(FIRMWARE_DIR, "build", "make.lock"), "w") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            subprocess.run(["make", "-s", "-C", FIRMWARE_DIR, f"DEFS={os.environ.get('MAZEFW_DEFS', '')}"],
                           check=True)
        lib = ctypes.CDLL(LIBRARY)
        p, i32p, u16p = ctypes.c_void_p, ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_uint16)
        lib.sim_new.restype = p
        lib.sim_new.argtypes = []
        lib.sim_free.argtypes = [p]
        lib.sens_step.argtypes = [p, u16p, ctypes.c_int16, u16p]
        lib.sens_telemetry.argtypes = [p, i32p]
        lib.pi_forward.argtypes = [p]
        lib.sim_start.argtypes = [p, ctypes.c_uint8, ctypes.c_uint8]
        lib.ctrl_step.argtypes = [p, i32p]
        lib.sim_linearise.restype = ctypes.c_int32
        lib.sim_linearise.argtypes = [ctypes.c_int32, ctypes.c_int32]
        lib.ctrl_step_policy.argtypes = [p, i32p, ctypes.c_int16, ctypes.c_int16]
        lib.sim_policy_obs.argtypes = [p, i32p]
        i16p = ctypes.POINTER(ctypes.c_int16)
        lib.sim_policy_features.argtypes = [p, i16p]
        lib.sim_policy_net_size.restype = ctypes.c_int32
        lib.sim_policy_net_size.argtypes = []
        lib.sim_set_net.argtypes = [p, i16p]
        lib.sim_policy_act.argtypes = [i16p, i16p, i16p]
        lib.sim_policy_pwm.argtypes = [ctypes.c_int16, ctypes.c_int16, ctypes.c_uint8, ctypes.c_uint8, i32p]
        lib.ctrl_step_net.argtypes = [p, i32p]
        lib.sim_route.restype = ctypes.c_int32
        lib.sim_route.argtypes = [p, ctypes.POINTER(ctypes.c_uint8)]
        _lib = lib
    return _lib


@dataclass(frozen=True)
class Telemetry:
    """What Sensormodul publishes: centimetres (DIST_NONE = no wall), the
    tape offset (-50..50, TAPE_GOAL on a cross line), the heading in tenths
    of a degree."""
    left: int
    right: int
    front: int
    tape: int
    heading_ddeg: int
    rear: int


@dataclass(frozen=True)
class Outputs:
    """Styrmodul's outputs after a step."""
    left_pwm: int
    left_dir: int
    right_pwm: int
    right_dir: int
    fork_us: int        # servo pulse: GRIPPER_LOWERED_US .. GRIPPER_RAISED_US
    phase: int          # PHASE_*
    lifted: bool        # the object is held up: the competition's clock runs
    state: int          # motion_state_t, for traces
    policy: bool = False  # the motors are a learned policy's, not the PID's

    @property
    def motors(self):
        """As robot.step() takes them: left PWM, left dir, right PWM, right dir."""
        return self.left_pwm, self.left_dir, self.right_pwm, self.right_dir


@dataclass(frozen=True)
class PolicyObs:
    """Styrmodul's side of a policy's observation (sim_policy_obs())."""
    corridor: bool      # the latest step was corridor driving: the policy's turn
    heading_err: int    # corridor heading minus the gyro's, tenths of a degree
    returning: bool     # on the way back
    next_move: int      # the next move on the route back (ROUTE_MOVES index), -1 if none
    left_pwm: int       # the latest motor commands, negative backwards
    right_pwm: int


def linearise(channel: int, adc: int) -> int:
    """Sensormodul's linearisation of one channel: ADC value -> cm."""
    return _load().sim_linearise(channel, adc)


def net_size() -> int:
    """How many int16 weights the integer network takes (policy_net_t)."""
    return _load().sim_policy_net_size()


def net_array(weights):
    """Weights (net_size() integers, rl/export.py) as the C array the
    library reads; keep it alive while a Firmware uses it."""
    if len(weights) != net_size():
        raise ValueError(f"{len(weights)} weights, the network takes {net_size()}")
    return (ctypes.c_int16 * len(weights))(*weights)


def policy_act(net, obs) -> tuple[int, int]:
    """The integer network on one Q12 observation: speed and steer, Q12."""
    lib = _load()
    o = (ctypes.c_int16 * POLICY_OBS)(*obs)
    a = (ctypes.c_int16 * POLICY_ACT)()
    lib.sim_policy_act(net, o, a)
    return a[0], a[1]


def policy_pwm(speed: int, steer: int, pid_left: int, pid_right: int) -> tuple[int, int]:
    """The PID's PWM corrected by speed and steer (Q12), as Styrmodul would."""
    out = (ctypes.c_int32 * 2)()
    _load().sim_policy_pwm(speed, steer, pid_left, pid_right, out)
    return out[0], out[1]


class Firmware:
    def __init__(self):
        self._lib = _load()
        self._h = self._lib.sim_new()
        if not self._h:
            raise MemoryError("sim_new() failed")
        self._ir = (ctypes.c_uint16 * IR_COUNT)()
        self._tape = (ctypes.c_uint16 * TAPE_COUNT)()
        self._out = (ctypes.c_int32 * 9)()
        self._obs = (ctypes.c_int32 * 6)()
        self._features = (ctypes.c_int16 * POLICY_OBS)()
        self._net = None

    def close(self):
        if self._h:
            self._lib.sim_free(self._h)
            self._h = None

    def __del__(self):
        self.close()

    def sens_step(self, ir_adc, gyro_raw: int, tape_raw=(0,) * TAPE_COUNT) -> None:
        """Sensormodul, one 20 ms tick. ir_adc in the order RIGHT, LEFT,
        FRONT_LEFT, FRONT_RIGHT, REAR; tape_raw high over tape."""
        self._ir[:] = ir_adc
        self._tape[:] = tape_raw
        self._lib.sens_step(self._h, self._ir, gyro_raw, self._tape)

    def telemetry(self) -> Telemetry:
        out = (ctypes.c_int32 * 6)()
        self._lib.sens_telemetry(self._h, out)
        return Telemetry(*out)

    def forward(self) -> None:
        """The Pi, one 20 ms period: the latest telemetry on to Styrmodul."""
        self._lib.pi_forward(self._h)

    def start(self, speed: int = 90, profile: int = PROFILE_SAFE) -> None:
        """Start in autonomous mode, as the Pi sends it."""
        self._lib.sim_start(self._h, speed, profile)

    def set_net(self, net):
        """The integer network (net_array()) that step(net=True) drives with."""
        self._net = net
        self._lib.sim_set_net(self._h, net)

    def step(self, policy: tuple[int, int] | None = None, net: bool = False) -> Outputs:
        """Styrmodul, one 25 ms tick. policy: speed and steer corrections,
        Q12, applied to the PID's PWM when the step ends in corridor driving.
        net: the integer network of set_net() drives there instead."""
        o = self._out
        if net:
            self._lib.ctrl_step_net(self._h, o)
        elif policy is None:
            self._lib.ctrl_step(self._h, o)
            o[8] = 0
        else:
            self._lib.ctrl_step_policy(self._h, o, *policy)
        return Outputs(o[0], o[1], o[2], o[3], o[4], o[5], bool(o[6]), o[7], bool(o[8]))

    def policy_obs(self) -> PolicyObs:
        """What a policy sees besides the telemetry, after the latest step."""
        self._lib.sim_policy_obs(self._h, self._obs)
        o = self._obs
        return PolicyObs(bool(o[0]), o[1], bool(o[2]), o[3], o[4], o[5])

    def policy_features(self) -> tuple[int, ...]:
        """The policy's observation now, Q12 (firmware/policy/policy.c),
        moving its memory of the step before on: once per policy step."""
        self._lib.sim_policy_features(self._h, self._features)
        return tuple(self._features)

    def route(self) -> str:
        """Styrmodul's route from the entrance, oldest move first, as
        S(traight), R(ight), B(ack), L(eft)."""
        out = (ctypes.c_uint8 * ROUTE_MAX)()
        n = self._lib.sim_route(self._h, out)
        return "".join(ROUTE_MOVES[m] for m in out[:n])
