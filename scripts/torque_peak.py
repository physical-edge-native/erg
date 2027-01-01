"""Where the torque condition L5 comes from (Issue #252): the base controller alone at 0.1 m/s with the servo model.

    uv run python scripts/torque_peak.py where [--servo-params FILE]
    uv run python scripts/torque_peak.py sweep [--servo-params FILE] [--set kp=7,8,9,10] [--set armature=0.005,0.01]

`where`: per leg and joint, the 95th percentile of |torque| / stall torque, and for the worst joint the share of time
above LIMIT, the gait phase of those samples and the joint's speed (one run, servo randomised, seed 900001).
`sweep`: the worst joint's 95th percentile with one servo value changed at a time (servo not randomised, seeds
900001-900003, 10 s); without --set, the table of docs/research/2027-01-01-torque-margin-l5.md.
--servo-params: a servo model file (Issue #219), e.g. the bench fit of M3b, in place of erg/servo.py's values.
Scratch measurements for a research note, not pass conditions. Written with an AI assistant.
"""

import argparse
import dataclasses
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from erg import base_controller as bc  # noqa: E402
from erg import env as env_mod  # noqa: E402
from erg import robot  # noqa: E402
from erg.servo import ServoParams  # noqa: E402

LIMIT = 0.5
COMMAND = (0.1, 0.0, 0.0)
SEEDS = (900001, 900002, 900003)
DEFAULT_SWEEP = {"kp": (6.7, 26.7), "armature": (0.0, 0.005, 0.01, 0.054), "friction": (0.0, 0.136),
                 "delay": (0.0, 0.03), "stall_torque": (1.5,), "no_load_speed": (1.5,)}  # the last two: factors
FACTORS = ("stall_torque", "no_load_speed")


def trace(params: ServoParams, seed: int, randomize: bool, seconds: float):
    """|torque| / stall (steps, 4, 3), gait phase (steps, 4) and |joint speed| (steps, 4, 3), from 5 s on."""
    e = env_mod.Env(servo=params, randomize_servo=randomize, command_ramp=bc.COMMAND_RAMP)
    obs = e.reset(seed, COMMAND)
    ctrls = [bc.LegController(leg) for leg in bc.LEGS]
    tq, ph, vel = [], [], []
    for k in range(round(seconds / bc.DT)):
        outs = [c.step(bc.leg_input(obs[i], leg)) for i, (c, leg) in enumerate(zip(ctrls, bc.LEGS))]
        obs = e.step(np.array([list(o.targets) + list(o.message) for o in outs]), freq=[o.freq for o in outs])
        if k >= round(5.0 / bc.DT):
            tq.append(np.abs(e.data.actuator_force).reshape(4, 3) / params.stall_torque)
            ph.append(e.phase.copy())
            vel.append(np.abs(obs[:, 3:6]))
    return np.array(tq), np.array(ph), np.array(vel)


def peak(params: ServoParams) -> tuple[float, float]:
    p = [float(np.percentile(trace(params, s, False, 10.0)[0], 95, axis=0).max()) for s in SEEDS]
    return min(p), max(p)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["where", "sweep"])
    ap.add_argument("--servo-params", type=Path)
    ap.add_argument("--set", action="append", default=[], metavar="NAME=V1,V2", help="sweep these values instead")
    a = ap.parse_args()
    base = ServoParams.from_file(a.servo_params) if a.servo_params else ServoParams()
    if a.what == "where":
        tq, ph, vel = trace(base, SEEDS[0], True, 12.0)
        p95 = np.percentile(tq, 95, axis=0)
        for leg, row in zip(bc.LEGS, p95):
            print(leg, " ".join(f"{j} {v:.2f}" for j, v in zip(robot.JOINTS_PER_LEG, row)))
        i, j = np.unravel_index(p95.argmax(), p95.shape)
        hi = tq[:, i, j] > LIMIT
        print(f"worst: {bc.LEGS[i]} {robot.JOINTS_PER_LEG[j]}; above {LIMIT} in {hi.mean():.1%} of the time; "
              f"gait phase of those samples in tenths of the cycle: "
              f"{np.histogram(ph[hi, i], bins=10, range=(0, 1))[0].tolist()}; joint speed then "
              f"{vel[hi, i, j].mean():.2f} rad/s, otherwise {vel[~hi, i, j].mean():.2f}")
        print("mean per joint kind:", np.round(tq.mean(axis=(0, 1)), 3).tolist(),
              "root mean square:", np.round(np.sqrt((tq ** 2).mean(axis=(0, 1))), 3).tolist())
        return
    sweep = {s.split("=")[0]: tuple(float(x) for x in s.split("=")[1].split(",")) for s in a.set} or DEFAULT_SWEEP
    print("unchanged: {:.2f}-{:.2f}".format(*peak(base)))
    for name, values in sweep.items():
        for v in values:
            value = getattr(base, name) * v if (name in FACTORS and not a.set) else v
            lo, hi = peak(dataclasses.replace(base, **{name: value}))
            print(f"{name} {value:.4g}: {lo:.2f}-{hi:.2f}")


if __name__ == "__main__":
    main()
