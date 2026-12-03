"""Body targets with a head allowance (Issue #125): the redesign's body targets for the model without a head and with
each candidate head of erg/design.py (HEAD_CANDIDATES), with the model's position actuators and with the servo model.

Usage: uv run python scripts/head_allowance.py [--servo]
"""

import argparse
import dataclasses
import sys
from pathlib import Path

import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from erg import body_targets, design, servo  # noqa: E402

HEAD_ALLOWANCE = 0.100  # kg: with a head, the mass target is body_targets' target plus this (maintainer, #125 and #126)
SHOWN = ("mass", "height_over_half_width", "tipping_angle_deg", "com_offset_x", "trot_torque_p95", "trot_torque_max",
         "stand_up_torque_max")


def rows(servo_params=None) -> dict:
    out = {}
    for name, head in {"none": None, **design.HEAD_CANDIDATES}.items():
        m = mujoco.MjModel.from_xml_string(design.mjcf(head))
        out[name] = dataclasses.asdict(body_targets.compute(m, servo=servo_params))
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--servo", action="store_true", help="use the servo model of erg/servo.py (nominal parameters)")
    args = ap.parse_args()
    table = rows(servo.ServoParams() if args.servo else None)
    print("head".ljust(16) + "".join(n.rjust(24) for n in SHOWN))
    for name, t in table.items():
        def ok(n, v, head=name != "none"):
            if n == "mass" and head:  # about 1.35 kg with a head (#126), within the 100 g allowance (#125)
                return v <= body_targets.TARGETS["mass"][1] + HEAD_ALLOWANCE
            return body_targets.meets(n, v)
        cells = [f"{t[n]:.4g}" + ("" if ok(n, t[n]) else " MISSES") for n in SHOWN]
        print(name.ljust(16) + "".join(c.rjust(24) for c in cells))


if __name__ == "__main__":
    main()
