"""Leg proportions study (Issue #124): the body targets of erg/body_targets.py over a grid of thigh and shank lengths.

Research script, not a pass/fail check. For each (thigh, shank) pair, the model is regenerated in memory from
erg/design.py with:
- the standing foot depth kept at design.STAND_DEPTH (the body height stays comparable), so the standing knee angle
  changes;
- the printed thigh and shank links' masses scaled with their lengths, and the push rod's mass with the rod's length
  (thigh minus the knee servo's offset); the servos, the foot and the torso are unchanged;
- the same base gait (erg/gait.py, inverse kinematics with the new lengths).
Then erg.body_targets.compute() gives the targets with the model's position actuators, as in the redesign record.

    uv run python scripts/leg_proportions.py [--thigh 80,90,95,100,110] [--shank 80,90,100,110]

Not covered here: collisions of the longer or shorter parts with the torso (CAD), the push rod's buckling, and the
knee direction (a separate part of #124).
"""

import argparse
import dataclasses
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from erg import body_targets as bt, design as D, gait, robot  # noqa: E402

BASE = dict(thigh=D.THIGH, shank=D.SHANK, thigh_link=D.THIGH_LINK, shank_link=D.SHANK_LINK, push_rod=D.PUSH_ROD)


def targets(thigh: float, shank: float) -> dict:
    D.THIGH, D.SHANK = thigh, shank
    gait.THIGH, gait.SHANK = thigh, shank
    D.THIGH_LINK = BASE["thigh_link"] * thigh / BASE["thigh"]
    D.SHANK_LINK = BASE["shank_link"] * shank / BASE["shank"]
    D.PUSH_ROD = BASE["push_rod"] * (thigh - D.KNEE_SERVO_DOWN) / (BASE["thigh"] - D.KNEE_SERVO_DOWN)
    robot.STAND = np.array([0.0, *D.stand_angles()] * len(robot.LEGS))
    m = mujoco.MjModel.from_xml_string(D.mjcf())
    t = dataclasses.asdict(bt.compute(m))
    t["missed"] = [k for k in bt.TARGETS if not bt.meets(k, t[k])]
    t["stand_knee_deg"] = float(np.degrees(robot.STAND[2]))
    return t


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--thigh", default="80,90,95,100,110", help="mm")
    ap.add_argument("--shank", default="80,90,100,110", help="mm")
    a = ap.parse_args()
    out = {}
    for th in (float(x) / 1000 for x in a.thigh.split(",")):
        for sh in (float(x) / 1000 for x in a.shank.split(",")):
            out[f"{th * 1000:.0f}/{sh * 1000:.0f}"] = targets(th, sh)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
