"""The arms of the ablation study of Issue #226 (docs/design/2027-01-01-per-leg-ablations.md), the measure of
success, and the command that trains and evaluates one arm and seed.

    uv run python -m erg.walk.arms run P0 0 --out runs            # one arm, one seed, the base budget
    uv run python -m erg.walk.arms run P0 0 --out runs --stages 1,2,4   # and on to 2 and 4 times the budget
    uv run python -m erg.walk.arms list

`run` prints one line "RESULT {json}" per stage: whether and when the run reached Q on its training metrics, the
evaluation of the policy at the end of the stage, and the learning curves thinned to every CURVE_EVERY-th update.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil

from . import evaluate, train

BASE_STEPS = 20_004_864  # gauss's budget: 1,628 updates of 512 environments x 24 steps
SEEDS = (0, 1, 2, 3, 4)
# Q at erg's size, as gauss fixed it on 2026-12-04: bounds on the training metrics, held for HOLD updates in a row.
Q_BOUNDS = {"lin_vel_err": 0.035, "yaw_rate_err": 0.22, "fall_rate": 0.05}
HOLD = 20
CURVE_EVERY = 20

P = ["--form", "split"]
ARMS = {
    # references: the two set-ups of gauss's result
    "C0": [],  # whole-body, 256-128-64
    "P0": P + ["--hidden", "32,32"],  # per-leg as gauss ran it
    # the per-leg network's size (check-list item 18)
    "P64": P + ["--hidden", "64,64"],
    "P256": P + ["--hidden", "256,128,64"],
    # item 28: every leg sees the whole body's state
    "W32": P + ["--hidden", "32,32", "--leg-sees", "whole"],
    "W256": P + ["--hidden", "256,128,64", "--leg-sees", "whole"],
    # item 29, reversed: the critic sees one leg's view only (in every other arm it sees the whole body)
    "L32": P + ["--hidden", "32,32", "--critic-sees", "own"],
    # item 30: a link to the diagonal leg (sampled messages, as P0)
    "D32": P + ["--hidden", "32,32", "--links", "all"],
    # items 14 and 30: messages computed inside the network; then more exchanges, the diagonal link, a global model
    "N1": P + ["--hidden", "32,32", "--comm", "net"],
    "N2": P + ["--hidden", "32,32", "--comm", "net", "--rounds", "2"],
    "N4": P + ["--hidden", "32,32", "--comm", "net", "--rounds", "4"],
    "ND": P + ["--hidden", "32,32", "--comm", "net", "--links", "all"],
    "NG": P + ["--hidden", "32,32", "--comm", "net", "--global-model"],
    # the repaired form proposed before the runs: a Structure-Native Model (per-leg models of 64, two exchanges per
    # step, a global model)
    "R": P + ["--hidden", "64,64", "--comm", "net", "--rounds", "2", "--global-model"],
}

# Diagnostics, written down in docs/design/2027-01-01-per-leg-ablations.md after W256 failed and before they ran.
# They are not arms of the study: a run request names them explicitly.
DIAGNOSTICS = {
    # W256 and P0 without the sampled message values: a leg sends its foot contact only
    "XW": P + ["--hidden", "256,128,64", "--leg-sees", "whole", "--comm", "contact"],
    "XP": P + ["--hidden", "32,32", "--comm", "contact"],
}
# Added on 2027-01-02, after the study's runs, for gal's comparison (gal#72; conditions in gal's record
# docs/design/2027-01-02-c0l-and-global-model-test.md): C0 trained behind the links to the leg boards.
LATER = {
    "C0L": ["--central-links"],
}
ALL = {**ARMS, **DIAGNOSTICS, **LATER}


def q_reached(log: list[dict], upto_steps: int | None = None) -> dict | None:
    """The first update from which HOLD updates in a row meet Q_BOUNDS (an update in which no episode ended has a
    fall rate of 0), among the updates up to `upto_steps` environment steps; None if there is none."""
    streak = 0
    for i, rec in enumerate(log):
        if upto_steps is not None and rec["env_steps"] > upto_steps:
            break
        ok = True
        for k, hi in Q_BOUNDS.items():
            v = rec.get(k)
            if v is None and k == "fall_rate":
                v = 0.0
            ok = ok and v is not None and v <= hi
        streak = streak + 1 if ok else 0
        if streak == HOLD:
            first = log[i - HOLD + 1]
            return {"update": first["update"], "env_steps": first["env_steps"]}
    return None


def read_log(run_dir: str) -> list[dict]:
    with open(os.path.join(run_dir, "log.jsonl")) as f:
        return [json.loads(x) for x in f if x.strip()]


def summary(run_dir: str, arm: str, seed: int, stage: int) -> dict:
    log = read_log(run_dir)
    last = log[-HOLD:]
    mean = lambda k: round(sum(r[k] or 0.0 for r in last) / len(last), 4)  # noqa: E731
    keys = ("env_steps", "lin_vel_err", "yaw_rate_err", "fall_rate", "ep_len", "mean_step_reward", "std",
            "msg_mean_abs", "msg_mean_std_over_states")
    curve = [{**{k: r.get(k) for k in keys if k in r}, "terms": r["reward_terms_per_step"]}
             for r in log if r["update"] % CURVE_EVERY == 0]
    with open(os.path.join(run_dir, "config.json")) as f:
        config = json.load(f)
    return {"arm": arm, "seed": seed, "stage": stage, "env_steps": log[-1]["env_steps"], "q": q_reached(log),
            "end": {k: mean(k) for k in ("lin_vel_err", "yaw_rate_err", "fall_rate", "ep_len")},
            "eval": evaluate.evaluate(os.path.join(run_dir, "last.pt")), "sizes": config["sizes"],
            "commit": config["commit"], "cpu_s": log[-1]["cpu_s"], "wall_s": log[-1]["wall_s"], "curve": curve}


def run(arm: str, seed: int, out: str, stages=(1,), base_steps: int = BASE_STEPS, extra=()) -> list[dict]:
    run_dir = os.path.join(out, f"{arm}-{seed}")
    results = []
    for stage in stages:
        train.main(["--out", run_dir, "--seed", str(seed), "--steps", str(stage * base_steps), "--resume", "--quiet",
                    *ALL[arm], *extra])
        res = summary(run_dir, arm, seed, stage)
        shutil.copy(os.path.join(run_dir, "last.pt"), os.path.join(run_dir, f"stage{stage}.pt"))
        with open(os.path.join(run_dir, f"result-stage{stage}.json"), "w") as f:
            json.dump(res, f)
        print("RESULT " + json.dumps(res, separators=(",", ":")), flush=True)
        results.append(res)
    return results


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    r = sub.add_parser("run")
    r.add_argument("arm", choices=sorted(ALL))
    r.add_argument("seed", type=int)
    r.add_argument("--out", default="runs")
    r.add_argument("--stages", default="1", help="multiples of the base budget to stop and evaluate at, e.g. 1,2,4")
    r.add_argument("--base-steps", type=int, default=BASE_STEPS)
    args = ap.parse_args(argv)
    if args.cmd == "list":
        for name, a in ARMS.items():
            print(name, " ".join(a))
        return
    run(args.arm, args.seed, args.out, [int(x) for x in args.stages.split(",")], args.base_steps)


if __name__ == "__main__":
    main()
