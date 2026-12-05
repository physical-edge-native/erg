"""Damping of the leg servos in simulation (Issue #128; docs/design/2026-12-02-safety-states.md).

The leg firmware damps a joint with a *soft hold*: every control period it sets the servo's goal to the joint's present
position and lowers the servo's torque limit to DAMP_TORQUE of the stall torque. The goal follows the joint, so the
servo resists motion only within each period: the robot is not held up but sinks slowly and comes to rest lying.

`damp` runs the same rule on the servo model (erg/servo.py), so that the stop behaviour is checked in MuJoCo before
the firmware has it.
"""

import mujoco
import numpy as np

from erg import robot

DAMP_TORQUE = 0.25  # fraction of the stall torque: the servo's torque limit register at 250 (of 1000) while damping


def damp(model: mujoco.MjModel, data: mujoco.MjData, sv, seconds: float, record=None) -> None:
    """Damp all twelve joints for `seconds`: each control period, command the present joint positions; each
    simulation step, cap the drive torque at DAMP_TORQUE of the stall torque (after the servo model's own limits).
    `record(data)` is called after every simulation step if given."""
    substeps = round(robot.CONTROL_PERIOD / model.opt.timestep)
    cap = DAMP_TORQUE * sv.p.stall_torque
    for _ in range(round(seconds / robot.CONTROL_PERIOD)):
        sv.command(data.qpos[7:].copy())
        for _ in range(substeps):
            u = sv.apply(data)
            np.clip(u, -cap, cap, out=data.ctrl)
            mujoco.mj_step(model, data)
            if record is not None:
                record(data)
