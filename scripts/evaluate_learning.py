"""Evaluate policies trained on the base controller against the pass conditions of
docs/design/2026-11-27-learning-setup.md (Issue #82), next to the base controller alone.

    uv run python scripts/evaluate_learning.py runs/split-0 runs/split-1 ... --out results.json [--servo-params FILE]

--servo-params: a servo model file (Issue #219), for the base controller and every policy; each run must have been
trained with the same parameters (its run.json), or the script stops. Without it, ServoParams() as before.

Each run directory holds agent.pt and run.json (scripts/train.py). Every policy and the base controller alone walk
20 s from standing for each command, with the servo model randomised from each evaluation seed, and are measured over
5-20 s (erg.base_controller.run).
"""

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from erg import base_controller as bc  # noqa: E402
from erg import ppo  # noqa: E402
from erg.servo import ServoParams  # noqa: E402

SEEDS = [900001, 900002, 900003, 900004, 900005]  # not used by any training episode
FORWARD = [(0.05, 0.0, 0.0), (0.1, 0.0, 0.0), (0.15, 0.0, 0.0)]
TURN = [(0.1, 0.0, 0.3), (0.1, 0.0, -0.3)]
COMMANDS = FORWARD + TURN
SECONDS, WINDOW = 20.0, 5.0
FORWARD_TOL, DRIFT_SPEED, DRIFT_YAW = 0.2, 0.03, 0.1  # L1
TURN_TOL, TURN_FORWARD_TOL = 0.3, 0.3  # L2
SMOOTH_FACTOR = 1.2  # L4
TORQUE_P95 = 0.5  # L5
SMOOTH_COMMAND = TORQUE_COMMAND = (0.1, 0.0, 0.0)
# Structure-Native runs (#228) are also evaluated with the global model absent, as a policy named "<run>|no-global";
# and every policy's standing still at a zero command is reported (not one of L1-L5).
NO_GLOBAL = "|no-global"
STAND = (0.0, 0.0, 0.0)


def load(run_dir: Path) -> ppo.PolicyAdjust:
    """The trained agent of a run, with the hold or ramp of its adjustments it was trained with (#86; runs made
    before #86 have no "interpolate" in their configuration and held the adjustments)."""
    present = not str(run_dir).endswith(NO_GLOBAL)
    run_dir = Path(str(run_dir).removesuffix(NO_GLOBAL))
    config = json.loads((run_dir / "run.json").read_text())["config"]
    agent = ppo.Agent(config["form"], "base")
    agent.load_state_dict(torch.load(run_dir / "agent.pt"))
    return ppo.PolicyAdjust(agent, interpolate=bool(config.get("interpolate", False)), global_present=present)


def measure(job) -> dict:
    """One 20 s run: job = (run directory or None for the base controller alone, command, seed[, servo parameters
    as ServoParams.to_dict, or None for ServoParams()])."""
    torch.set_num_threads(1)
    run_dir, command, seed = job[:3]
    params = job[3] if len(job) > 3 else None
    yaw_integral = job[4] if len(job) > 4 else 0.0  # the base controller's, for every run and for "base" (#266)
    adjust = load(Path(run_dir)) if run_dir else None
    servo = ServoParams.from_dict(params) if params is not None else ServoParams()
    r = bc.run(command, seed=seed, seconds=SECONDS, window=WINDOW, servo=servo, randomize_servo=True,
               adjust=adjust, yaw_integral=yaw_integral)
    start = round(WINDOW / bc.DT)
    return {"policy": run_dir or "base", "command": list(command), "seed": seed, "forward": r.forward,
            "sideways": r.sideways, "yaw_rate": r.yaw_rate, "fell": r.fell, "max_tilt_deg": r.max_tilt_deg,
            "torque_p95": r.torque_p95, "torque_max": r.torque_max,
            "second_difference": float(np.abs(np.diff(r.targets[start:], 2, axis=0)).mean())}


def conditions(rows: list, base_rows: list) -> dict:
    """Pass (True) or fail of L1-L5 for one policy's rows, with the failures listed."""
    base_d2 = {r["seed"]: r["second_difference"] for r in base_rows if tuple(r["command"]) == SMOOTH_COMMAND}
    fails = {k: [] for k in ("L1", "L2", "L3", "L4", "L5")}
    for r in rows:
        c = tuple(r["command"])
        tag = f"{c} seed {r['seed']}"
        if c in FORWARD:
            if abs(r["forward"] - c[0]) > FORWARD_TOL * c[0]:
                fails["L1"].append(f"{tag}: forward {r['forward']:.3f}")
            if abs(r["sideways"]) > DRIFT_SPEED:
                fails["L1"].append(f"{tag}: sideways {r['sideways']:.3f}")
            if abs(r["yaw_rate"]) > DRIFT_YAW:
                fails["L1"].append(f"{tag}: yaw {r['yaw_rate']:.3f}")
        if c in TURN:
            if abs(r["yaw_rate"] - c[2]) > TURN_TOL * abs(c[2]):
                fails["L2"].append(f"{tag}: yaw {r['yaw_rate']:.3f}")
            if abs(r["forward"] - c[0]) > TURN_FORWARD_TOL * c[0]:
                fails["L2"].append(f"{tag}: forward {r['forward']:.3f}")
        if r["fell"]:
            fails["L3"].append(f"{tag}: fell")
        if c == SMOOTH_COMMAND:
            if r["second_difference"] > SMOOTH_FACTOR * base_d2[r["seed"]]:
                fails["L4"].append(f"{tag}: {r['second_difference']:.5f} against {base_d2[r['seed']]:.5f}")
        if c == TORQUE_COMMAND and r["torque_p95"] > TORQUE_P95:
            fails["L5"].append(f"{tag}: {r['torque_p95']:.3f}")
    return fails


def summary(rows: list) -> dict:
    """Ranges over seeds per command, and the mean absolute relative tracking error (reported, not a condition)."""
    out = {}
    for c in COMMANDS:
        sel = [r for r in rows if tuple(r["command"]) == c]
        out[str(c)] = {k: [min(r[k] for r in sel), max(r[k] for r in sel)]
                       for k in ("forward", "sideways", "yaw_rate", "torque_p95", "second_difference", "max_tilt_deg")}
    err = []
    for r in rows:
        c = r["command"]
        err.append(abs(r["forward"] - c[0]) / c[0])
        if c[2]:
            err.append(abs(r["yaw_rate"] - c[2]) / abs(c[2]))
    out["mean_relative_tracking_error"] = float(np.mean(err))
    return out


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("runs", nargs="*", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--servo-params", type=Path, default=None, help="servo model file (Issue #219)")
    p.add_argument("--yaw-integral", type=float, default=0.0,
                   help="the base controller's yaw integral (#264), for the base controller and every policy (#266)")
    a = p.parse_args()
    params = ServoParams.from_file(a.servo_params).to_dict() if a.servo_params else None
    for d in a.runs:
        if json.loads((d / "run.json").read_text())["config"].get("yaw_integral", 0.0) != a.yaw_integral:
            sys.exit(f"{d} was trained with another yaw integral than --yaw-integral gives")
        trained = json.loads((d / "run.json").read_text())["config"].get("servo_params")
        if trained != params:
            sys.exit(f"{d} was trained with other servo parameters than --servo-params gives: "
                     f"{'ServoParams()' if trained is None else 'a servo model file'}")
    names = []
    for d in a.runs:
        names.append(str(d))
        if json.loads((d / "run.json").read_text())["config"]["form"] == "snm":
            names.append(str(d) + NO_GLOBAL)
    jobs = [(None, c, s, params, a.yaw_integral) for c in COMMANDS + [STAND] for s in SEEDS]
    jobs += [(n, c, s, params, a.yaw_integral) for n in names for c in COMMANDS + [STAND] for s in SEEDS]
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(measure, jobs))
    base_rows = [r for r in rows if r["policy"] == "base"]
    report = {"rows": rows, "policies": {}, "servo_params": params, "yaw_integral": a.yaw_integral}
    for name in ["base"] + names:
        stand = [r for r in rows if r["policy"] == name and tuple(r["command"]) == STAND]
        sel = [r for r in rows if r["policy"] == name and tuple(r["command"]) != STAND]
        fails = conditions(sel, base_rows)
        report["policies"][name] = {"pass": {k: not v for k, v in fails.items()}, "failures": fails,
                                    "summary": summary(sel),
                                    "stand": {"falls": sum(r["fell"] for r in stand),
                                              "max_speed": max(float(np.hypot(r["forward"], r["sideways"]))
                                                               for r in stand),
                                              "max_yaw_rate": max(abs(r["yaw_rate"]) for r in stand)}}
        print(name, " ".join(f"{k}:{'pass' if not v else 'FAIL'}" for k, v in fails.items()),
              f"tracking error {report['policies'][name]['summary']['mean_relative_tracking_error']:.3f}")
        for c in COMMANDS:
            s = report["policies"][name]["summary"][str(c)]
            print("   ", c, " ".join(f"{k} {v[0]:.4f}..{v[1]:.4f}" for k, v in s.items()))
    a.out.write_text(json.dumps(report, indent=1))


if __name__ == "__main__":
    main()
