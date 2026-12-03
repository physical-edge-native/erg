"""Where the base controller's walk is limited (Issue #156): research script, not a pass/fail check.

Walks the base controller (erg.base_controller) with the servo model of erg.servo, its delay, gains and friction
drawn per seed as in training (randomize_servo), for each forward command, and reports per joint type (abduction,
hip flexion, knee):
- p95 of |drive torque| / stall torque, and the fraction of time the drive torque is at the stall limit;
- p95 of |joint speed| / no-load speed;
and for the body: the forward speed reached, the largest tilt, falls, and the stance feet's slip (mean horizontal
speed of a foot while its touch sensor is on).

Gait parameters can be overridden for a sweep (they are module constants of erg.base_controller and erg.gait):

    uv run python scripts/walk_limits.py --speeds 0.1,0.2,0.3,0.4 --seeds 0,1,2 [--period 0.45] [--step-height 0.012]
        [--stance 0.5] [--swing-ramp 0.25] [--depth 0.140] [--position-actuators]
"""

import argparse
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from erg import base_controller as bc, design, env as env_mod, gait, robot, servo as servo_mod  # noqa: E402

TYPES = ("abduction", "hip", "knee")  # actuator order per leg: abduction, hip flexion, knee


def walk(command, seed, seconds=12.0, window=4.0, position_actuators=False, nominal=False, delay=None, ramp=0.0):
    params = servo_mod.ServoParams.position_actuator() if position_actuators else servo_mod.ServoParams()
    if delay is not None:
        params = servo_mod.ServoParams(delay=delay)
    e = env_mod.Env(links="neighbours", wire=False, servo=params,
                    randomize_servo=not (position_actuators or nominal or delay is not None))
    obs = e.reset(seed, command)
    ctrls = [bc.LegController(leg) for leg in bc.LEGS]
    torso = e.model.body("torso").id
    feet = [e.model.geom(f"{leg}_foot").id for leg in bc.LEGS]
    steps, start = round(seconds / bc.DT), round(window / bc.DT)
    dadr = e.servo.dadr
    u_all, dq_all, vel, slip = [], [], [], []
    max_tilt, min_h = 0.0, np.inf
    for k in range(steps):
        if ramp > 0.0:  # the operator's command rises from zero over `ramp` seconds (Issue #157)
            f = min(1.0, (k + 1) * bc.DT / ramp)
            obs[:, 18:21] = np.asarray(command) * f  # the command in each leg's observation (erg.env)
        outs = [c.step(bc.leg_input(obs[i], leg)) for i, (c, leg) in enumerate(zip(ctrls, bc.LEGS))]
        actions = np.array([list(o.targets) + list(o.message) for o in outs])
        obs = e.step(actions, freq=[o.freq for o in outs])
        d = e.data
        up = d.xmat[torso].reshape(3, 3)[2, 2]
        max_tilt = max(max_tilt, float(np.degrees(np.arccos(np.clip(up, -1, 1)))))
        min_h = min(min_h, float(d.xpos[torso, 2]))
        if k >= start:
            u_all.append(np.abs(d.ctrl.copy()))
            dq_all.append(np.abs(d.qvel[dadr].copy()))
            yaw = bc._yaw(d.qpos[3:7])
            v = d.qvel[:2]
            vel.append(np.cos(yaw) * v[0] + np.sin(yaw) * v[1])
            for i, g in enumerate(feet):
                if obs[i, 15] > 0.5:  # contact flag in the leg's observation
                    vg = np.zeros(6)
                    mujoco.mj_objectVelocity(e.model, d, mujoco.mjtObj.mjOBJ_GEOM, g, vg, 0)
                    slip.append(float(np.hypot(vg[3], vg[4])))
    u = np.array(u_all).reshape(-1, 4, 3) / e.servo.p.stall_torque
    dq = np.array(dq_all).reshape(-1, 4, 3) / e.servo.p.no_load_speed
    out = {"forward": float(np.mean(vel)), "tilt": max_tilt,
           "fell": bool(max_tilt > bc.FALL_TILT_DEG or min_h < bc.FALL_HEIGHT),
           "slip": float(np.mean(slip)) if slip else 0.0}
    for j, name in enumerate(TYPES):
        out[f"{name}_torque_p95"] = float(np.percentile(u[:, :, j], 95))
        out[f"{name}_saturated"] = float(np.mean(u[:, :, j] > 0.999))
        out[f"{name}_speed_p95"] = float(np.percentile(dq[:, :, j], 95))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--speeds", default="0.1,0.2,0.3,0.4")
    ap.add_argument("--seeds", default="0,1,2")
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--period", type=float)
    ap.add_argument("--step-height", type=float)
    ap.add_argument("--stance", type=float)
    ap.add_argument("--swing-ramp", type=float)
    ap.add_argument("--depth", type=float)
    ap.add_argument("--position-actuators", action="store_true")
    ap.add_argument("--ramp", type=float, default=0.0, help="seconds over which the command rises from zero")
    ap.add_argument("--nominal", action="store_true", help="the servo model's nominal values, not randomised")
    ap.add_argument("--delay", type=float, help="the servo model with this fixed delay (s), not randomised")
    a = ap.parse_args()
    if a.period:
        gait.PERIOD = bc.PERIOD = a.period
    if a.step_height is not None:
        bc.STEP_HEIGHT = a.step_height
    if a.stance:
        bc.STANCE = a.stance
    if a.swing_ramp:
        bc.SWING_RAMP = a.swing_ramp
    if a.depth:
        design.STAND_DEPTH = a.depth
    for v in (float(s) for s in a.speeds.split(",")):
        runs = [walk((v, 0.0, 0.0), int(s), a.seconds, position_actuators=a.position_actuators, nominal=a.nominal,
                     delay=a.delay, ramp=a.ramp)
                for s in a.seeds.split(",")]
        agg = {k: (max(r[k] for r in runs) if k != "forward" else float(np.mean([r[k] for r in runs])))
               for k in runs[0] if k != "fell"}
        agg["falls"] = sum(r["fell"] for r in runs)
        agg["min_forward"] = min(r["forward"] for r in runs)
        print(json.dumps({"command": v, **{k: round(x, 3) for k, x in agg.items()}}), flush=True)


if __name__ == "__main__":
    main()
