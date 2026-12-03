"""Damping after a stop, in MuJoCo with the servo model (Issue #128, step 6 (a) in part;
docs/design/2026-12-02-safety-states.md).

Pass criteria, stated in the design record: after 2 s of an open-loop trot, damping on all twelve joints brings the
robot to rest lying within 15 s (it sinks over about 10 s until the knees reach their bent limit),
- sinking at no more than 0.1 m/s (no drop),
- staying upright (the body's z axis within about 18 degrees of vertical),
- with every joint within its range,
- and the drive torque never above DAMP_TORQUE of the stall torque.
"""

import mujoco
import numpy as np

from erg import design, gait, robot, safety, servo


def trot_then_damp(seconds=15.0):
    m, sv = servo.load()
    d = mujoco.MjData(m)
    robot.reset_standing(m, d)
    mujoco.mj_forward(m, d)
    sv.reset(d, robot.STAND)
    substeps = round(robot.CONTROL_PERIOD / m.opt.timestep)
    for k in range(100):  # 2 s of the hand-made trot, open loop
        s = (k * robot.CONTROL_PERIOD / gait.PERIOD) % 1.0
        sv.command(np.concatenate([gait.leg_targets((s + o) % 1.0, 0.04) for o in (0.0, 0.5, 0.5, 0.0)]))
        for _ in range(substeps):
            sv.apply(d)
            mujoco.mj_step(m, d)
    log = {"vz": [], "z": [], "u": []}

    def record(data):
        log["vz"].append(float(data.qvel[2]))
        log["z"].append(float(data.xpos[1][2]))
        log["u"].append(float(np.max(np.abs(data.ctrl))))
    safety.damp(m, d, sv, seconds, record)
    return m, sv, d, {k: np.array(v) for k, v in log.items()}


def test_damping_lays_the_robot_down_slowly():
    m, sv, d, log = trot_then_damp()
    assert log["vz"].min() > -0.1, log["vz"].min()
    last = log["z"][-round(1.0 / m.opt.timestep):]  # the last second
    assert last.max() - last.min() < 0.002, "not at rest"
    assert log["z"][-1] < 0.05, log["z"][-1]  # lying: the body far below its standing height (0.15 m)
    assert d.xmat[1][8] > 0.95
    assert log["u"].max() <= safety.DAMP_TORQUE * sv.p.stall_torque + 1e-12
    q = d.qpos[7:].reshape(4, 3)
    for lo_hi, col in ((design.ABD_RANGE, 0), (design.FLEX_RANGE, 1), (design.KNEE_RANGE, 2)):
        assert np.all(q[:, col] >= lo_hi[0] - 0.02) and np.all(q[:, col] <= lo_hi[1] + 0.02), (col, q[:, col])
