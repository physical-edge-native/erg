"""Write a URDF description of the robot from the MJCF model (Issue #52).

The MJCF model (models/quadruped.xml, generated from erg/design.py) stays the one source and the description used for
training; the URDF is generated from it for tools that read URDF (Isaac Lab and others) and is committed as
models/quadruped.urdf. scripts/make_urdf.py writes it; tests/test_urdf.py checks that the committed file is what this
module writes and that MuJoCo, loading the URDF, finds the same bodies, masses, inertias, joints and foot positions.

The model is read with MuJoCo's model specification (mujoco.MjSpec), which gives the values as written in the MJCF with
the default classes applied, so the numbers are copied, not recomputed. Kept as in the MJCF:
- links: one per body, with mass, centre of mass and the full inertia tensor (`fullinertia` in MJCF order
  ixx iyy izz ixy ixz iyz, written in URDF order ixx ixy ixz iyy iyz izz);
- joints: revolute, with origin, axis, range, damping and friction loss; effort limit = the actuator's force range
  (the servo's stall torque); velocity limit = the servo's no-load speed (erg.robot.SERVO_NO_LOAD_SPEED, the value
  the MJCF's joint damping is computed from);
- collision and visual shapes: boxes and spheres as they are; a capsule becomes a cylinder plus a sphere at each end
  (URDF has no capsule).
Not in the URDF (see docs/design/2026-11-24-robot-and-comparison.md, "URDF"): the floating base (the root link has no
joint; a URDF user adds the floating base in their simulator), sensors (IMU sites, foot touch sensors, joint and
actuator sensors), the position actuators and their gain, joint armature, contact settings (friction, contact
groups) and the simulation options.
"""

from pathlib import Path

import mujoco
import numpy as np

from erg import design, robot

URDF_PATH = robot.MODEL_PATH.with_suffix(".urdf")


def _num(x: float) -> str:
    """Shortest text that reads back as the same double; no negative zero."""
    x = float(x)
    if x == 0.0:
        return "0"
    if x.is_integer() and abs(x) < 1e15:
        return str(int(x))
    return repr(x)


def _vec(v) -> str:
    return " ".join(_num(x) for x in v)


def _rpy(quat) -> tuple:
    """Roll, pitch, yaw (URDF's fixed-axis x-y-z convention) of a unit quaternion (w, x, y, z)."""
    w, x, y, z = (float(c) for c in np.asarray(quat) / np.linalg.norm(quat))
    if (w, x, y, z) == (1.0, 0.0, 0.0, 0.0):
        return (0.0, 0.0, 0.0)
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return (roll, pitch, yaw)


def _origin(pos, quat) -> str:
    return f'<origin xyz="{_vec(pos)}" rpy="{_vec(_rpy(quat))}"/>'


def _quat_z_to(d) -> np.ndarray:
    """Unit quaternion that turns the z axis onto the direction d."""
    d = np.asarray(d, dtype=float) / np.linalg.norm(d)
    z = np.array([0.0, 0.0, 1.0])
    c = float(np.dot(z, d))
    if c > 1.0 - 1e-15:
        return np.array([1.0, 0.0, 0.0, 0.0])
    if c < -1.0 + 1e-15:
        return np.array([0.0, 1.0, 0.0, 0.0])
    axis = np.cross(z, d)
    q = np.array([1.0 + c, *axis])
    return q / np.linalg.norm(q)


def _shapes(geom) -> list:
    """(origin, shape element) pairs for one MJCF geom, in the body's frame."""
    t = geom.type
    if t == mujoco.mjtGeom.mjGEOM_BOX:
        return [(_origin(geom.pos, geom.quat), f'<box size="{_vec(2 * np.asarray(geom.size))}"/>')]
    if t == mujoco.mjtGeom.mjGEOM_SPHERE:
        return [(_origin(geom.pos, geom.quat), f'<sphere radius="{_num(geom.size[0])}"/>')]
    if t == mujoco.mjtGeom.mjGEOM_CAPSULE:
        r = geom.size[0]
        if not np.isnan(geom.fromto[0]):
            a, b = np.asarray(geom.fromto[:3]), np.asarray(geom.fromto[3:])
            mid, length, quat = (a + b) / 2, float(np.linalg.norm(b - a)), _quat_z_to(b - a)
        else:
            mid, length, quat = np.asarray(geom.pos), 2 * float(geom.size[1]), np.asarray(geom.quat)
            # the capsule's axis is its local z axis
            w, x, y, z = quat / np.linalg.norm(quat)
            half = (length / 2) * np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
            a, b = mid - half, mid + half
        return [
            (_origin(mid, quat), f'<cylinder radius="{_num(r)}" length="{_num(length)}"/>'),
            (_origin(a, (1, 0, 0, 0)), f'<sphere radius="{_num(r)}"/>'),
            (_origin(b, (1, 0, 0, 0)), f'<sphere radius="{_num(r)}"/>'),
        ]
    raise ValueError(f"geom type {t} has no URDF shape")  # plane: only the floor, which is not part of the robot


def _inertia(body) -> str:
    if not body.explicitinertial:
        raise ValueError(f"body {body.name} has no explicit <inertial>")
    ixx, iyy, izz, ixy, ixz, iyz = body.fullinertia
    if np.isnan(ixx):
        raise ValueError(f"body {body.name}: give the inertia as fullinertia")
    return (
        f'    <inertial>\n      {_origin(body.ipos, body.iquat)}\n      <mass value="{_num(body.mass)}"/>\n'
        f'      <inertia ixx="{_num(ixx)}" ixy="{_num(ixy)}" ixz="{_num(ixz)}" iyy="{_num(iyy)}" iyz="{_num(iyz)}"'
        f' izz="{_num(izz)}"/>\n    </inertial>\n'
    )


def urdf(model_path: Path = robot.MODEL_PATH) -> str:
    spec = mujoco.MjSpec.from_file(str(model_path))
    effort = {a.target: a.forcerange[1] for a in spec.actuators}
    links, joints = [], []

    def add(body, parent):
        text = f'  <link name="{body.name}">\n' + _inertia(body)
        for g in body.geoms:
            for origin, shape in _shapes(g):
                for kind in ("visual", "collision"):
                    text += f"    <{kind}>\n      {origin}\n      <geometry>{shape}</geometry>\n    </{kind}>\n"
        links.append(text + "  </link>\n")
        if parent is not None:
            (j,) = body.joints  # one hinge per moving body, checked by tests/test_robot_model.py
            if j.type != mujoco.mjtJoint.mjJNT_HINGE or np.any(j.pos != 0):
                raise ValueError(f"joint {j.name}: only hinges at the body's origin convert")
            joints.append(
                f'  <joint name="{j.name}" type="revolute">\n'
                f'    <parent link="{parent.name}"/>\n    <child link="{body.name}"/>\n'
                f"    {_origin(body.pos, body.quat)}\n"
                f'    <axis xyz="{_vec(j.axis)}"/>\n'
                f'    <limit lower="{_num(j.range[0])}" upper="{_num(j.range[1])}" effort="{_num(effort[j.name])}"'
                f' velocity="{_num(robot.SERVO_NO_LOAD_SPEED)}"/>\n'
                f'    <dynamics damping="{_num(j.damping[0])}" friction="{_num(j.frictionloss)}"/>\n'
                f"  </joint>\n"
            )
        for child in body.bodies:
            add(child, body)

    (root,) = spec.worldbody.bodies
    if [j.type for j in root.joints] != [mujoco.mjtJoint.mjJNT_FREE]:
        raise ValueError("the root body must have one free joint")
    add(root, None)
    body = f'<robot name="{spec.modelname}">\n' + "".join(links) + "".join(joints) + "</robot>\n"
    return (
        "<?xml version=\"1.0\"?>\n"
        "<!-- Generated by scripts/make_urdf.py from models/quadruped.xml (Issue #52); do not edit.\n"
        f"     Model revision {design.MODEL_REVISION}, sha256 {design.content_hash(body)} of the robot element (Issue #181).\n"
        "     The MJCF model is the description used for training. Not carried over: the floating base (add it in your\n"
        "     simulator), sensors, actuators and their gains, joint armature, contact settings. See erg/urdf.py. -->\n"
        + body
    )
