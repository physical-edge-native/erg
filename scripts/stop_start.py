"""Stop and start again on command at the demonstration's walking speed (Issue #228; coordinator, 2027-01-01).

    uv run python scripts/stop_start.py runs/snm-0 runs/snm-1 ... --out stop_start.json

Each policy (scripts/train.py's run directories; Structure-Native runs also with the global model absent) and the base
controller alone walk this schedule from standing, with the servo model randomised from each evaluation seed
(900001-900005, as scripts/evaluate_learning.py):

    0-8 s     forward SPEED (the command rises over the first 2 s, as in every evaluation)
    8-12 s    zero command, given at once
    12-20 s   forward SPEED again, given at once

Checks, written before the first run of this script:
    T1  no fall in the 20 s
    T2  stopped: mean speed over 10-12 s at most STOP_SPEED (5 % of the largest forward command, the floor of #163)
    T3  walking again: mean forward speed over 15-20 s within 20 % of SPEED
    T4  smoothness: mean |second difference| of the joint targets over the 20 s at most 1.2 times the base
        controller's on the same evaluation seed (L4's measure and factor, over the whole schedule)
Reported: the distance travelled after the stop command until the speed (mean over 0.2 s) stays under STOP_SPEED, the
time that takes, and the time after the start command until the speed (mean over 1 s) is within 20 % of SPEED.
Policies were trained with one constant command per episode; a change of command within an episode is new to them.
"""

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from erg import base_controller as bc  # noqa: E402
from erg import env as env_mod  # noqa: E402
from erg.servo import ServoParams  # noqa: E402
import evaluate_learning as ev  # noqa: E402

SPEED = 0.10  # m/s
T_STOP, T_START, T_END = 8.0, 12.0, 20.0
STOP_SPEED = 0.05 * float(env_mod.COMMAND_MAX[0])  # 0.0115 m/s


def measure(job) -> dict:
    torch.set_num_threads(1)
    name, seed = job
    adjust = ev.load(Path(name)) if name else None
    e = env_mod.Env(servo=ServoParams(), randomize_servo=True, command_ramp=bc.COMMAND_RAMP)
    obs = e.reset(seed, (SPEED, 0.0, 0.0))
    ctrls = [bc.LegController(leg) for leg in bc.LEGS]
    torso = e.model.body("torso").id
    n = round(T_END / bc.DT)
    k_stop, k_start = round(T_STOP / bc.DT), round(T_START / bc.DT)
    speed, fwd, pos, targets = [], [], [], []
    fell = False
    for k in range(n):
        if k == k_stop:
            e.command_target = np.zeros(3)
            e.command = np.zeros(3)
            obs = e.observe()
        if k == k_start:
            e.command_target = np.array([SPEED, 0.0, 0.0])
            e.command = e.command_target.copy()
            obs = e.observe()
        adjs = adjust(k, obs) if adjust is not None else [None] * 4
        outs = [c.step(bc.leg_input(obs[i], leg), adjs[i]) for i, (c, leg) in enumerate(zip(ctrls, bc.LEGS))]
        actions = np.array([list(o.targets) + list(o.message) for o in outs])
        targets.append(actions[:, :3].copy())
        obs = e.step(actions, freq=[o.freq for o in outs])
        yaw = bc._yaw(e.data.qpos[3:7])
        v = e.data.qvel[:2]
        fwd.append(np.cos(yaw) * v[0] + np.sin(yaw) * v[1])
        speed.append(float(np.hypot(v[0], v[1])))
        pos.append(e.data.qpos[:2].copy())
        up = e.data.xmat[torso].reshape(3, 3)[2, 2]
        fell = fell or np.degrees(np.arccos(np.clip(up, -1, 1))) > bc.FALL_TILT_DEG or e.data.xpos[torso, 2] < bc.FALL_HEIGHT
    speed, fwd, pos = np.array(speed), np.array(fwd), np.array(pos)
    w = round(0.2 / bc.DT)
    smooth = np.convolve(speed, np.ones(w) / w, mode="valid")  # smooth[i]: mean over steps i .. i + w - 1
    over = np.nonzero(smooth[k_stop:k_start - w] > STOP_SPEED)[0]
    k_still = k_stop + (over[-1] + 1 if len(over) else 0)  # from here the speed stays under the bound until the start
    w1 = round(1.0 / bc.DT)
    run1 = np.convolve(fwd, np.ones(w1) / w1, mode="valid")
    ok = np.nonzero(np.abs(run1[k_start:] - SPEED) <= 0.2 * SPEED)[0]
    return {"policy": name or "base", "seed": seed, "fell": bool(fell),
            "stopped_speed": float(speed[round(10.0 / bc.DT):k_start].mean()),
            "restart_forward": float(fwd[round(15.0 / bc.DT):].mean()),
            "second_difference": float(np.abs(np.diff(np.array(targets), 2, axis=0)).mean()),
            "stop_distance": float(np.linalg.norm(pos[k_still] - pos[k_stop])),
            "stop_distance_to_start": float(np.linalg.norm(pos[k_start - 1] - pos[k_stop])),
            "stop_time": float((k_still - k_stop) * bc.DT),
            "restart_time": float((ok[0] + w1) * bc.DT) if len(ok) else None}


def checks(rows: list, base: dict) -> dict:
    return {"T1": all(not r["fell"] for r in rows),
            "T2": all(r["stopped_speed"] <= STOP_SPEED for r in rows),
            "T3": all(abs(r["restart_forward"] - SPEED) <= 0.2 * SPEED for r in rows),
            "T4": all(r["second_difference"] <= ev.SMOOTH_FACTOR * base[r["seed"]] for r in rows)}


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("runs", nargs="*", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--workers", type=int, default=4)
    a = p.parse_args()
    names = [None]
    for d in a.runs:
        names.append(str(d))
        if json.loads((d / "run.json").read_text())["config"]["form"] == "snm":
            names.append(str(d) + ev.NO_GLOBAL)
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(measure, [(n, s) for n in names for s in ev.SEEDS]))
    base = {r["seed"]: r["second_difference"] for r in rows if r["policy"] == "base"}
    report = {"rows": rows, "policies": {}}
    for n in names:
        sel = [r for r in rows if r["policy"] == (n or "base")]
        c = checks(sel, base)
        rng = lambda k: [min(r[k] for r in sel), max(r[k] for r in sel)]  # noqa: E731
        restart = [r["restart_time"] for r in sel]
        report["policies"][n or "base"] = {"pass": c, **{k: rng(k) for k in (
            "stopped_speed", "restart_forward", "second_difference", "stop_distance", "stop_distance_to_start",
            "stop_time")}, "restart_time": None if None in restart else [min(restart), max(restart)]}
        s = report["policies"][n or "base"]
        print(n or "base", " ".join(f"{k}:{'pass' if v else 'FAIL'}" for k, v in c.items()),
              f"stop {s['stop_distance'][0]:.3f}-{s['stop_distance'][1]:.3f} m in {s['stop_time'][0]:.2f}-"
              f"{s['stop_time'][1]:.2f} s, restart {s['restart_time']}")
    a.out.write_text(json.dumps(report, indent=1))


if __name__ == "__main__":
    main()
