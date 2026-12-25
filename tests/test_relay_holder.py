"""The fuse and delay-off relay's holder under the floor (Issue #122, option A1 decided 2026-12-25).

Pass criteria:
- the holder lies under the floor inside the torso's length and width, behind the 5 V converter, without touching it
  or the battery tray (erg/torso_layout.py), and its box is the one in the model (a colliding geom);
- in the MuJoCo model, the stand-up sequence (from the back and from standing) and the trot (its joint targets at 0,
  0.1 and 0.23 m/s over a whole cycle) keep every leg at least MIN_CLEARANCE from the holder. The check of 2026-12-25
  found 13.2 mm (24 stand-up runs) and 13.9 mm (trot). Poses of the full joint range that touch it (inward abduction)
  are a known limit (erg/design.py).
"""

import mujoco
import numpy as np
import pytest

from erg import design, gait, righting, robot
from erg import torso_layout as TL

MIN_CLEARANCE = 0.010  # m


def test_holder_fits_under_the_floor():
    h = TL.relay_holder()
    (x, y, z), (sx, sy, sz) = h.centre, h.size
    assert -TL.LENGTH / 2 <= x - sx / 2 and x + sx / 2 <= TL.LENGTH / 2
    assert -TL.WIDTH / 2 <= y - sy / 2 and y + sy / 2 <= TL.WIDTH / 2
    assert z + sz / 2 <= TL.FLOOR_Z - TL.T + 1e-9
    assert not TL.overlap(h, TL.converter()) and not TL.overlap(h, TL.battery_tray())
    m = robot.load()
    g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "relay_holder")
    assert g >= 0 and m.geom_conaffinity[g] == 2  # it collides with the legs, as the converter does
    assert np.allclose(m.geom_size[g] * 2, design.RELAY_HOLDER_SIZE, atol=1e-4)


def _leg_geoms(m):
    return [g for g in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or "")[:2]
            in robot.LEGS]


def _distance(m, d, box, legs):
    return min(mujoco.mj_geomDistance(m, d, box, g, 0.2, None) for g in legs)


def test_trot_keeps_clear_of_the_holder():
    m = robot.load()
    d = mujoco.MjData(m)
    box = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "relay_holder")
    legs = _leg_geoms(m)
    worst = 1.0
    for v in (0.0, 0.1, 0.23):
        for t in np.arange(0.0, gait.PERIOD, 0.01):
            mujoco.mj_resetData(m, d)
            d.qpos[7:] = gait.trot_targets(t, v)
            mujoco.mj_kinematics(m, d)
            worst = min(worst, _distance(m, d, box, legs))
    assert worst >= MIN_CLEARANCE, worst


@pytest.mark.parametrize("roll", [np.pi, 0.0], ids=["back", "standing"])
def test_stand_up_keeps_clear_of_the_holder(roll):
    m = robot.load()
    d = mujoco.MjData(m)
    box = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "relay_holder")
    legs = _leg_geoms(m)
    d.qpos[2], d.qpos[3:7] = 0.15, [np.cos(roll / 2), np.sin(roll / 2), 0.0, 0.0]
    d.qpos[7:] = robot.STAND
    mujoco.mj_forward(m, d)
    for _ in range(500):
        d.ctrl[:] = robot.STAND
        mujoco.mj_step(m, d)
    moves = righting.sequence(robot.STAND.copy(), 1)
    sub = round(robot.CONTROL_PERIOD / m.opt.timestep)
    worst = 1.0
    for k in range(round(righting.duration(moves) / robot.CONTROL_PERIOD) + 1):
        d.ctrl[:] = righting.targets_at(moves, k * robot.CONTROL_PERIOD)
        for _ in range(sub):
            mujoco.mj_step(m, d)
        worst = min(worst, _distance(m, d, box, legs))
    assert d.xmat[1][8] > 0.95  # it stood up
    assert worst >= MIN_CLEARANCE, worst
