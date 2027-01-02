"""Visual meshes from the CAD in the MuJoCo model (Issue #113), for images and videos only.

The model used for training and evaluation (models/quadruped.xml) keeps its boxes, capsules and spheres. This module
builds a second model from it that adds the CAD parts of body L1 as **visual-only** mesh geoms: contype and
conaffinity 0 (no collision), mass 0 (every body already has its own <inertial>, so geoms add nothing to it), and their
own geom group, VISUAL_GROUP. tests/test_visual.py checks that a simulation gives the same bits with and without them.

Parts (from erg/cad_leg.py, MJF print geometry at the joint angles 0; millimetres in the CAD, metres in the model):
- torso body: the printed torso with its holders (cad_leg.print_torso), the lid and the four abduction servos;
- each leg's hip body: the shoulder and the hip flexion servo; thigh body: the thigh and the knee servo; shank body:
  the shank, the foot, its pin and the switch. The crank and the push rod are left out: they turn with the knee
  about other axes, so no single body carries them.
- the other legs are the front-left leg's parts mirrored as erg.cad_leg.is_mirrored says (right legs across the XZ
  plane; the hind legs' hip parts also across the YZ plane, as the hind abduction servos face backwards).

The meshes are made from the CAD each time (a few seconds) and are not kept in the repository.

Written with an AI assistant.
"""

from __future__ import annotations

import re
import tempfile
from functools import lru_cache
from pathlib import Path

import mujoco
from build123d import Plane, Pos, Solid, export_stl, mirror

from erg import cad_l1 as L
from erg import cad_leg, robot

VISUAL_GROUP = 3
RGBA = {"printed": "0.93 0.93 0.91 1", "servo": "0.15 0.15 0.17 1"}

# part name -> (MuJoCo body suffix, kind) for the front-left leg (cad_leg.leg_solids)
LEG_PARTS = {
    "shoulder": ("hip", "printed"), "hip_servo": ("hip", "servo"),
    "thigh": ("thigh", "printed"), "knee_servo": ("thigh", "servo"),
    "shank": ("shank", "printed"), "foot": ("shank", "printed"), "foot_pin": ("shank", "printed"),
    "switch": ("shank", "servo"),
}
# the front-left bodies' origins in the torso frame (mm), at the joint angles 0
ORIGIN = {"hip": (L.HIP_X, L.HIP_Y, 0.0), "thigh": (L.HIP_X, L.LEG_Y, 0.0), "shank": (L.HIP_X, L.LEG_Y, cad_leg.KNEE_Z)}


def _local(solid: Solid, body: str) -> Solid:
    x, y, z = ORIGIN[body]
    return Pos(-x, -y, -z) * solid


def _for_leg(solid: Solid, leg: str, body: str) -> Solid:
    """The front-left part, in its body's frame, as it is on `leg`."""
    sx = 1 if leg[0] == "F" else -1
    sy = 1 if leg[1] == "L" else -1
    if sy < 0:
        solid = mirror(solid, Plane.XZ)
    if sx < 0 and body == "hip":
        solid = mirror(solid, Plane.YZ)
    return solid


@lru_cache(maxsize=1)
def meshes() -> dict[str, tuple[str, str, bytes]]:
    """{mesh name: (MuJoCo body, kind, STL bytes)} for every visual part."""
    out: dict[str, tuple[str, str, bytes]] = {}
    parts = [("torso", "torso", cad_leg.print_torso(), "printed"), ("torso", "lid", L.lid(), "printed")]
    servo = L.abd_servo_loc() * cad_leg.servo()
    for name, s in (("abd_servo_FL", servo), ("abd_servo_FR", mirror(servo, Plane.XZ)),
                    ("abd_servo_HL", mirror(servo, Plane.YZ)), ("abd_servo_HR", mirror(mirror(servo, Plane.XZ), Plane.YZ))):
        parts.append(("torso", name, s, "servo"))
    leg = cad_leg.leg_solids(0.0, 0.0, 0.0)
    for leg_name in robot.LEGS:
        for part, (body, kind) in LEG_PARTS.items():
            s = _for_leg(_local(leg[part], body), leg_name, body)
            parts.append((f"{leg_name}_{body}", f"{leg_name}_{part}", s, kind))
    with tempfile.TemporaryDirectory() as tmp:
        for body, name, s, kind in parts:
            path = Path(tmp) / f"{name}.stl"
            export_stl(s, str(path), tolerance=0.05, angular_tolerance=0.2)
            out[name] = (body, kind, path.read_bytes())
    return out


def visual_xml() -> tuple[str, dict[str, bytes]]:
    """The model's MJCF with the visual meshes added, and the mesh files as MuJoCo assets."""
    xml = robot.MODEL_PATH.read_text(encoding="utf-8")
    ms = meshes()
    asset = "\n".join(f'    <mesh name="{n}" file="{n}.stl" scale="0.001 0.001 0.001"/>' for n in ms)
    # an off-screen buffer large enough for 1920 x 1080 images (scripts/render.py)
    xml = xml.replace("<worldbody>", f'<visual>\n    <global offwidth="1920" offheight="1080"/>\n  </visual>\n'
                      f"  <asset>\n{asset}\n  </asset>\n  <worldbody>", 1)
    for name, (body, kind, _) in ms.items():
        geom = (f'<geom name="vis_{name}" type="mesh" mesh="{name}" contype="0" conaffinity="0" mass="0" '
                f'group="{VISUAL_GROUP}" rgba="{RGBA[kind]}"/>')
        pattern = re.compile(rf'(<body name="{body}"[^>]*>)')
        xml, n = pattern.subn(lambda m, g=geom: m.group(1) + "\n        " + g, xml, count=1)
        assert n == 1, body
    return xml, {f"{n}.stl": data for n, (_, _, data) in ms.items()}


def load() -> mujoco.MjModel:
    """The robot's model with the visual meshes (for rendering only)."""
    xml, assets = visual_xml()
    return mujoco.MjModel.from_xml_string(xml, assets)
