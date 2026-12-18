"""The URDF generated from the MJCF model (Issue #52).

Pass criteria:
- the committed models/quadruped.urdf is exactly what scripts/make_urdf.py writes (so it cannot go stale);
- MuJoCo, loading the URDF, finds the same bodies with the same masses, centres of mass, inertias and positions as in
  the MJCF, bit for bit (the URDF copies the numbers as written in the MJCF; no tolerance is needed);
- the same 12 joints, in the same order, with the same ranges and axes, damping and friction loss; the effort and
  velocity limits are the servo's stall torque and no-load speed;
- in the standing posture, the feet are at the same positions relative to the torso, bit for bit;
- the total mass is the same.

To load the URDF with its root as a free body, the test adds MuJoCo's own loading options to the text it loads
(`fusestatic="false"` keeps the root link from being merged into the world; `discardvisual` drops the visual copies of
the shapes). The committed file stays plain URDF.
"""

import subprocess
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from erg import robot, urdf

ROOT = robot.MODEL_PATH.parent.parent
FOOT_RADIUS = 0.012


def load_urdf() -> mujoco.MjModel:
    text = urdf.URDF_PATH.read_text()
    tag = '<robot name="erg_quadruped">'
    assert tag in text
    options = '\n  <mujoco><compiler fusestatic="false" discardvisual="true"/></mujoco>'
    return mujoco.MjModel.from_xml_string(text.replace(tag, tag + options))


def names(m, obj, n):
    return [mujoco.mj_id2name(m, obj, i) for i in range(n)]


def test_committed_urdf_is_generated():
    assert urdf.URDF_PATH.read_text() == urdf.urdf()
    result = subprocess.run([sys.executable, str(ROOT / "scripts" / "make_urdf.py"), "--check"], cwd=ROOT)
    assert result.returncode == 0


def test_urdf_is_plain_urdf():
    root = ET.parse(urdf.URDF_PATH).getroot()
    assert root.tag == "robot"
    assert {c.tag for c in root} == {"link", "joint"}
    assert all(j.get("type") == "revolute" for j in root.iter("joint"))
    for limit in root.iter("limit"):
        assert float(limit.get("effort")) == robot.SERVO_STALL_TORQUE
        assert float(limit.get("velocity")) == robot.SERVO_NO_LOAD_SPEED


def test_bodies_and_inertias_match():
    mj, u = robot.load(), load_urdf()
    assert names(u, mujoco.mjtObj.mjOBJ_BODY, u.nbody) == names(mj, mujoco.mjtObj.mjOBJ_BODY, mj.nbody)
    assert u.body_subtreemass[0] == mj.body_subtreemass[0]
    assert np.array_equal(u.body_parentid, mj.body_parentid)
    for field in ("body_mass", "body_inertia", "body_ipos", "body_iquat", "body_quat"):
        assert np.array_equal(getattr(u, field), getattr(mj, field)), field
    # the root's position is where the MJCF places the robot above the floor; the URDF has no such placement
    assert np.array_equal(u.body_pos[2:], mj.body_pos[2:])


def test_joints_match():
    mj, u = robot.load(), load_urdf()
    assert u.njnt == 12 and all(t == mujoco.mjtJoint.mjJNT_HINGE for t in u.jnt_type)
    assert tuple(names(u, mujoco.mjtObj.mjOBJ_JOINT, u.njnt)) == robot.JOINT_NAMES
    assert np.array_equal(u.jnt_range, mj.jnt_range[1:])
    assert np.array_equal(u.jnt_axis, mj.jnt_axis[1:])
    assert np.array_equal(u.jnt_pos, mj.jnt_pos[1:])
    assert np.array_equal(u.dof_damping, mj.dof_damping[6:])
    assert np.array_equal(u.dof_frictionloss, mj.dof_frictionloss[6:])


def foot_positions(m: mujoco.MjModel, qpos_joints: np.ndarray) -> np.ndarray:
    """Positions of the four foot spheres in the torso's frame, with the joints at qpos_joints."""
    d = mujoco.MjData(m)
    d.qpos[m.nq - 12:] = qpos_joints
    mujoco.mj_kinematics(m, d)
    torso = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "torso")
    feet = []
    for leg in robot.LEGS:
        shank = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_shank")
        (g,) = [g for g in range(m.ngeom) if m.geom_bodyid[g] == shank and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE
                and m.geom_size[g, 0] == FOOT_RADIUS]
        rot = d.xmat[torso].reshape(3, 3)
        feet.append(rot.T @ (d.geom_xpos[g] - d.xpos[torso]))
    return np.array(feet)


def test_standing_feet_match():
    mj, u = robot.load(), load_urdf()
    a, b = foot_positions(mj, robot.STAND), foot_positions(u, robot.STAND)
    assert np.array_equal(a, b)
    assert np.all(a[:, 2] < -0.1)  # the feet are below the torso
