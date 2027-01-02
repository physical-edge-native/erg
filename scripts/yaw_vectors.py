"""Reference records of the base controller with the yaw integral, for the firmware's bit-for-bit check (#264).

    uv run python scripts/yaw_vectors.py --out vectors.json     (or import `records` from a test)

`records()` runs the four legs' controllers in the environment (messages between neighbours, the standing mode)
through a schedule that covers every rule of LegController.step's integral: walking with a turning command, a zero
command with the legs standing (the integral is kept), walking again, a window in which `gyro_valid` is False (kept,
still added), and the policy's adjustments drawn at random and held POLICY_PERIODS periods. Per leg and control
period it returns what the controller was given (the leg's observation row, the six raw adjustment values or None,
`stand`, `gyro_valid`) and what Python computed (joint targets, frequency correction, message, `hold`, and the
integral after the period), all as Python floats (doubles). The file form writes the doubles as 16 hex digits of
their IEEE-754 bits, big-endian.
"""
import argparse
import json
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from erg import base_controller as bc  # noqa: E402
from erg import env as env_mod  # noqa: E402
from erg import ppo, robot  # noqa: E402

STOP = (100, 150)  # control periods with a zero command (the legs stand)
INVALID = (170, 185)  # control periods in which gyro_valid is False


def records(command=(0.1, 0.0, 0.3), seed=0, steps=220, yaw_integral=0.5, yaw_leak=0.0, adjust=True,
            loss=0.0) -> list:
    e = env_mod.Env(links="neighbours", loss=loss, wire=False)
    obs = e.reset(seed, command)
    ctrls = [bc.LegController(leg, yaw_integral=yaw_integral, yaw_leak=yaw_leak) for leg in robot.LEGS]
    rng = np.random.Generator(np.random.PCG64([seed, 264]))
    rec = [[] for _ in robot.LEGS]
    a = np.zeros((env_mod.N_LEGS, bc.N_ADJUST))
    for k in range(steps):
        if k in STOP:
            c = np.zeros(3) if k == STOP[0] else np.array(command, dtype=np.float64)
            e.command_target, e.command = c.copy(), c.copy()
            obs = e.observe()
        if k % ppo.POLICY_PERIODS == 0:
            a = rng.normal(0.0, 0.8, (env_mod.N_LEGS, bc.N_ADJUST))
        valid = not INVALID[0] <= k < INVALID[1]
        outs = []
        for i, (c, leg) in enumerate(zip(ctrls, robot.LEGS)):
            x = bc.leg_input(obs[i], leg)
            stand = bc.stand_requested(x.command)
            o = c.step(x, bc.adjust_from_action(a[i]) if adjust else None, stand=stand, gyro_valid=valid)
            rec[i].append({"obs": [float(v) for v in obs[i]], "action": [float(v) for v in a[i]] if adjust else None,
                           "stand": bool(stand), "gyro_valid": bool(valid), "targets": list(o.targets),
                           "freq": o.freq, "message": list(o.message), "hold": bool(o.hold), "yaw_int": c.yaw_int})
            outs.append(o)
        actions = np.array([list(o.targets) + list(o.message) for o in outs])
        obs = e.step(actions, freq=[o.freq for o in outs], hold=[o.hold for o in outs])
    return rec


def _hex(x: float) -> str:
    return struct.pack(">d", float(x)).hex()


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--yaw-integral", type=float, default=0.5)
    p.add_argument("--yaw-leak", type=float, default=0.0)
    a = p.parse_args()
    rec = records(yaw_integral=a.yaw_integral, yaw_leak=a.yaw_leak)
    out = {"yaw_integral": a.yaw_integral, "yaw_leak": a.yaw_leak, "limit": bc.YAW_INTEGRAL_LIMIT,
           "legs": {leg: [{k: ([_hex(x) for x in v] if isinstance(v, list) else _hex(v) if isinstance(v, float) else v)
                           for k, v in r.items()} for r in rec[i]] for i, leg in enumerate(robot.LEGS)}}
    a.out.write_text(json.dumps(out))


if __name__ == "__main__":
    main()
