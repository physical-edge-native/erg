"""The one-leg check of milestone M4a (Issue #196; erg#109, option A).

One leg of body L1, with its foot in the air, follows the hand-made trot's joint targets for that leg. Three parts:

- `simulate`: the MuJoCo model with the torso held fixed in the air (its free joint removed), the servo model
  (erg.servo) on the joints, and one leg driven by the trot's targets every control period of 20 ms; the other legs
  hold the standing posture. Returns the leg's joint angles per period.
- `run`: the same targets sent to the leg's three servos over the servo bus adapter. Each period has one sync write
  (the firmware's path) and then a read of each servo. Each joint's zero and sign are as in the firmware: angle =
  sign · (position − zero) · 2π/4096. The torque is switched off at the end and on any error.
- `compare`: the RMS of measured minus simulated angles per joint, against the pass conditions of #109's M4: P1
  (RMS ≤ P1_RMS rad per joint) and P2 (no servo error flag).

Written with an AI assistant. Nothing here has run on a real leg yet.
"""

from __future__ import annotations

import math
import re
import time
from dataclasses import dataclass

import mujoco
import numpy as np

from erg import gait, robot, sts
from erg.bench import RAD_PER_STEP
from erg.servo import Servo, ServoParams

P1_RMS = 0.05  # rad per joint (#109, M4 P1)
CYCLES = 10  # trot cycles compared (#109)
SUBSTEPS = 10  # simulation steps of 2 ms per control period
HANG_HEIGHT = 0.5  # m, the fixed torso's height: every foot is well clear of the floor
COLUMNS = ("t", "target_abd", "target_flex", "target_knee", "abd", "flex", "knee")


def leg_slice(leg: str) -> slice:
    i = robot.LEGS.index(leg) * 3
    return slice(i, i + 3)


def targets(leg: str, t: float, speed: float) -> np.ndarray:
    """The 12 joint targets at time t: the trot's for `leg`, the standing posture for the others."""
    q = robot.STAND.copy()
    s = leg_slice(leg)
    q[s] = gait.trot_targets(t, speed)[s]
    return q


def hanging_model() -> mujoco.MjModel:
    """The robot's model with the torso fixed at HANG_HEIGHT (its free joint removed)."""
    xml = robot.MODEL_PATH.read_text(encoding="utf-8")
    xml, n = re.subn(r'\s*<freejoint name="root"/>', "", xml)
    assert n == 1, "the model's free joint was not found"
    xml, n = re.subn(r'<body name="torso" pos="0 0 [0-9.]+"', f'<body name="torso" pos="0 0 {HANG_HEIGHT}"', xml)
    assert n == 1, "the torso's position was not found"
    return mujoco.MjModel.from_xml_string(xml)


def simulate(leg: str = "FL", speed: float = 0.1, cycles: int = CYCLES, params: ServoParams | None = None) -> np.ndarray:
    """Rows of COLUMNS, one per control period: time, the leg's three targets, its three joint angles (rad)."""
    model = hanging_model()
    servo = Servo(model, params)
    data = mujoco.MjData(model)
    q0 = targets(leg, 0.0, speed)  # the run starts here too, after its ramp
    data.qpos[:] = q0
    mujoco.mj_forward(model, data)
    servo.reset(data, q0)
    s = leg_slice(leg)
    rows = []
    for k in range(round(cycles * gait.PERIOD / robot.CONTROL_PERIOD)):
        t = k * robot.CONTROL_PERIOD
        q_t = targets(leg, t, speed)
        servo.command(q_t)
        for _ in range(SUBSTEPS):
            servo.apply(data)
            mujoco.mj_step(model, data)
        rows.append([t, *q_t[s], *data.qpos[servo.qadr][s]])
    return np.array(rows)


@dataclass
class Joint:
    id: int  # servo id on the bus
    zero: int = 2048  # position (steps) at the joint's zero angle
    sign: int = 1  # +1 or -1, as the firmware's menuconfig

    def steps(self, angle: float) -> int:
        return min(max(math.floor(self.zero + self.sign * angle / RAD_PER_STEP + 0.5), 0), 4095)

    def angle(self, position: int) -> float:
        return self.sign * (position - self.zero) * RAD_PER_STEP


RUN_COLUMNS = COLUMNS + tuple(f"{k}_{j}" for k in ("load", "temperature", "error") for j in ("abd", "flex", "knee")) + (
    "voltage",)


def _send(port, packet: bytes, echo: bool) -> None:
    port.reset_input_buffer()
    port.write(packet)
    if echo:
        port.read(len(packet))


def _state(port, id_: int, echo: bool) -> sts.State:
    _send(port, sts.read(id_, sts.ADDR_PRESENT_POSITION, sts.BENCH_BLOCK), echo)
    return sts.parse_bench_block(port.read(sts.BENCH_BLOCK + 6), id_)


def _torque(port, joints, on: bool, echo: bool) -> None:
    for j in joints:
        _send(port, sts.write(j.id, sts.ADDR_TORQUE_ENABLE, [1 if on else 0]), echo)
        sts.parse_reply(port.read(6), j.id, 0)


def run(port, joints: list[Joint], leg: str = "FL", speed: float = 0.1, cycles: int = CYCLES, ramp: float = 2.0,
        echo: bool = False, clock=None, sleep=None, log=print, axes=(0, 1, 2)) -> np.ndarray:
    """Drive the leg's servos through the trot's targets, after `ramp` seconds from the present position to the
    first targets. `joints[i]` drives the leg's joint `axes[i]` (0 abduction, 1 hip flexion, 2 knee); a test may
    drive fewer than three. Returns rows of RUN_COLUMNS (angles in rad, NaN for a joint not driven; load in tenths
    of a percent; temperature in C; voltage in V, the lowest servo's)."""
    clock = clock or getattr(port, "clock", None) or time.perf_counter
    sleep = sleep or getattr(port, "sleep", None) or time.sleep
    s = leg_slice(leg)
    axes = list(axes)[:len(joints)]
    start = [j.angle(_state(port, j.id, echo).position) for j in joints]
    first = targets(leg, 0.0, speed)[s][axes]
    rows = []
    try:
        _send(port, sts.sync_write_goal([j.id for j in joints], [j.steps(a) for j, a in zip(joints, start)]), echo)
        _torque(port, joints, True, echo)
        t0 = clock()
        k_ramp = round(ramp / robot.CONTROL_PERIOD)
        k_run = round(cycles * gait.PERIOD / robot.CONTROL_PERIOD)
        for k in range(k_ramp + k_run):
            if k < k_ramp:
                f = (k + 1) / k_ramp
                goal = [a + f * (b - a) for a, b in zip(start, first)]
                t = None
            else:
                t = (k - k_ramp) * robot.CONTROL_PERIOD
                goal = list(targets(leg, t, speed)[s][axes])
            _send(port, sts.sync_write_goal([j.id for j in joints], [j.steps(a) for j, a in zip(joints, goal)]), echo)
            states = [_state(port, j.id, echo) for j in joints]
            if any(st.error for st in states):
                log("servo error flags: " + ", ".join(f"id {j.id} {st.error:#04x}" for j, st in zip(joints, states)))
            if t is not None:
                def spread(values):
                    out = [math.nan] * 3
                    for ax, v in zip(axes, values):
                        out[ax] = v
                    return out
                rows.append([t, *spread(goal), *spread([j.angle(st.position) for j, st in zip(joints, states)]),
                             *spread([st.load for st in states]), *spread([st.temperature for st in states]),
                             *spread([st.error for st in states]), min(st.voltage for st in states) / 10.0])
            wait = t0 + (k + 1) * robot.CONTROL_PERIOD - clock()
            if wait > 0:
                sleep(wait)
    finally:
        _torque(port, joints, False, echo)
    return np.array(rows)


@dataclass
class Result:
    rms: tuple  # rad per joint (abduction, hip flexion, knee); NaN for a joint not measured
    errors: int  # periods with any servo error flag
    p1: bool
    p2: bool


def compare(measured: np.ndarray, simulated: np.ndarray, errors=None) -> Result:
    """P1: the RMS of the measured minus the simulated angles per joint, over the rows both have (matched by row:
    both start at t = 0 with one row per control period). P2: no row with an error flag (`errors`: the error
    columns of a run, or None)."""
    m = min(len(measured), len(simulated))
    d = measured[:m, 4:7] - simulated[:m, 4:7]
    rms = tuple(float(np.sqrt(np.mean(d[:, i] ** 2))) if not np.isnan(d[:, i]).all() else math.nan for i in range(3))
    n_err = 0 if errors is None else int(np.sum(np.nan_to_num(errors[:m]).any(axis=1)))
    p1 = all(r <= P1_RMS for r in rms if not math.isnan(r))
    return Result(rms, n_err, p1, n_err == 0)
