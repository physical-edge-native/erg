"""Visual-only CAD meshes in the MuJoCo model (Issue #113).

Pass criteria:
- every added geom is a mesh in VISUAL_GROUP with contype and conaffinity 0, and every body keeps its mass and inertia;
- from the standing posture, 500 steps with the same changing joint targets give the same qpos and qvel, bit for bit,
  with and without the visual meshes (the model's revision 3 dynamics are unchanged);
- every body of the robot that carries parts gets its meshes.

Written with an AI assistant.
"""

import mujoco
import numpy as np
import pytest

from erg import robot, visual


@pytest.fixture(scope="module")
def models():
    return robot.load(), visual.load()


def test_visual_geoms_do_not_collide(models):
    base, vis = models
    added = [g for g in range(vis.ngeom) if (mujoco.mj_id2name(vis, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("vis_")]
    assert len(added) == vis.ngeom - base.ngeom == len(visual.meshes())
    for g in added:
        assert vis.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
        assert vis.geom_contype[g] == 0 and vis.geom_conaffinity[g] == 0
        assert vis.geom_group[g] == visual.VISUAL_GROUP
    assert np.array_equal(base.body_mass, vis.body_mass)
    assert np.array_equal(base.body_inertia, vis.body_inertia)
    assert np.array_equal(base.body_ipos, vis.body_ipos)
    bodies = {mujoco.mj_id2name(vis, mujoco.mjtObj.mjOBJ_BODY, vis.geom_bodyid[g]) for g in added}
    assert bodies == {"torso"} | {f"{leg}_{b}" for leg in robot.LEGS for b in ("hip", "thigh", "shank")}


def test_dynamics_are_bit_for_bit_unchanged(models):
    out = []
    for m in models:
        d = mujoco.MjData(m)
        robot.reset_standing(m, d)
        for k in range(500):
            d.ctrl[:] = robot.STAND + 0.3 * np.sin(0.02 * k + np.arange(m.nu))
            mujoco.mj_step(m, d)
        out.append((d.qpos.copy(), d.qvel.copy(), d.ncon))
    (q0, v0, n0), (q1, v1, n1) = out
    assert np.array_equal(q0, q1) and np.array_equal(v0, v1) and n0 == n1
