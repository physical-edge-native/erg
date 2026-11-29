"""The head allowance (Issue #125): an optional box on the torso's deck, off by default.

Pass criteria:
- without a head, erg.design.mjcf() is the committed model (scripts/make_model.py --check), so training and the body
  targets are unchanged;
- with each candidate head, the model's total mass grows by exactly the head's mass (to rounding of the written
  inertial values), the torso gains a geom named "head" on the deck at the front edge, inside the torso's footprint,
  and the robot still stands for 2 s with only its feet touching the floor.
"""

import mujoco
import numpy as np
import pytest

from erg import design, robot


def test_no_head_is_the_committed_model():
    assert design.mjcf() == robot.MODEL_PATH.read_text()
    assert design.mjcf(None) == design.mjcf()


@pytest.mark.parametrize("name", sorted(design.HEAD_CANDIDATES))
def test_head_adds_its_mass_and_stands(name):
    head = design.HEAD_CANDIDATES[name]
    plain = robot.load()
    m = mujoco.MjModel.from_xml_string(design.mjcf(head))
    assert abs(m.body_mass.sum() - plain.body_mass.sum() - head.mass) < 1e-5
    g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "head")
    assert g >= 0 and m.geom_bodyid[g] == mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "torso")
    x, y, z = m.geom_pos[g]
    assert abs(x) + m.geom_size[g][0] <= design.TORSO_SIZE[0] / 2 + 1e-9 and y == 0
    assert np.isclose(z - m.geom_size[g][2], design.TORSO_Z + design.TORSO_SIZE[2] / 2, atol=1e-4)  # on the deck
    d = mujoco.MjData(m)
    robot.reset_standing(m, d)
    feet = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"{leg}_foot") for leg in robot.LEGS}
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    for _ in range(1000):
        mujoco.mj_step(m, d)
        for c in d.contact[: d.ncon]:
            if floor in (c.geom1, c.geom2):
                assert {c.geom1, c.geom2} - {floor} <= feet
    assert d.qpos[2] > 0.10
