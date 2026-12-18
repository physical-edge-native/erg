"""Knee direction study (Issue #124, part 2): the body targets of erg/body_targets.py with the knees of the front and
hind legs bent backwards (as now) or forwards.

Research script, not a pass/fail check. A leg whose knee bends forwards is taken as the mirror image, front to back,
of the current leg: its hip flexion and knee angles change sign, its knee range becomes (0.2, 2.6) rad, and its joint
targets are the current inverse kinematics for the mirrored foot position, negated. The parts' masses and their
places along the leg are kept (they lie along the thigh and shank, so mirroring moves them little; an assumption).
The standing posture, the crouch of the stand-up test and the redesign record's trot are mirrored the same way.

    uv run python scripts/knee_direction.py

Not covered: the base controller's walking and the stand-up and roll-over sequence (both written for backward knees;
a forward-knee version would need its own controller mapping and a new searched sequence), and collisions of the
mirrored parts with the torso (CAD).
"""

import dataclasses
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from erg import body_targets as bt, design as D, gait, robot  # noqa: E402

ARRANGEMENTS = {  # knee bends forwards on these legs
    "all backwards (current)": (),
    "front backwards, hind forwards": ("HL", "HR"),
    "front forwards, hind backwards": ("FL", "FR"),
    "all forwards": ("FL", "FR", "HL", "HR"),
}
_TROT = gait.trot_targets
_STAND = robot.STAND.copy()
_CROUCH = bt.CROUCH.copy()


def _mirror(leg_values: np.ndarray, forward: tuple) -> np.ndarray:
    v = leg_values.reshape(4, 3).copy()
    for i, leg in enumerate(robot.LEGS):
        if leg in forward:
            v[i, 1:] *= -1
    return v.reshape(-1)


def targets(forward: tuple) -> dict:
    # standing: foot at STAND_FOOT_X ahead of the hip; a mirrored leg's angles are those of the foot at -x, negated
    x0 = D.STAND_FOOT_X
    D.STAND_FOOT_X = -x0
    mirrored_stand = np.array([0.0, *D.stand_angles()] * 4)
    D.STAND_FOOT_X = x0
    stand = _STAND.reshape(4, 3).copy()
    ms = mirrored_stand.reshape(4, 3)
    for i, leg in enumerate(robot.LEGS):
        if leg in forward:
            stand[i, 1:] = -ms[i, 1:]
    robot.STAND = stand.reshape(-1)
    bt.CROUCH = _mirror(_CROUCH, forward)

    def trot_targets(t, speed):
        out = _TROT(t, speed).reshape(4, 3).copy()
        stride = speed * gait.PERIOD / 2
        for i, leg in enumerate(robot.LEGS):
            if leg in forward:
                x, z = gait.foot_path((t / gait.PERIOD + gait.PHASE[leg]) % 1.0, stride)
                f, k = gait.leg_angles(-x, z)
                out[i, 1:] = (-f, -k)
        return out.reshape(-1)

    gait.trot_targets = trot_targets
    spec = mujoco.MjSpec.from_string(D.mjcf())
    for leg in forward:
        j = spec.joint(f"{leg}_knee")
        j.range = [-D.KNEE_RANGE[1], -D.KNEE_RANGE[0]]
        a = spec.actuator(f"{leg}_knee")
        a.ctrlrange = [-D.KNEE_RANGE[1], -D.KNEE_RANGE[0]]
    m = spec.compile()
    try:
        t = dataclasses.asdict(bt.compute(m))
    finally:
        gait.trot_targets = _TROT
        robot.STAND, bt.CROUCH = _STAND.copy(), _CROUCH.copy()
    t["missed"] = [k for k in bt.TARGETS if not bt.meets(k, t[k])]
    return t


def main() -> None:
    print(json.dumps({name: targets(fwd) for name, fwd in ARRANGEMENTS.items()}, indent=1))


if __name__ == "__main__":
    main()
