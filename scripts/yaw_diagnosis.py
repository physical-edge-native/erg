"""Where the base controller's yaw error comes from, and whether an integral term removes it (Issue #264).

    uv run python scripts/yaw_diagnosis.py --out yaw.json [--workers 4]

No training. The base controller alone walks 20 s per command and evaluation seed (900001-900005, measured over
5-20 s, as scripts/evaluate_learning.py) under the variants of docs/design/2027-01-02-base-controller-yaw.md, and
runs the stop-start schedule with the standing mode (scripts/stop_start.py) under the link settings A and B of
#260 (C reported). The hypotheses and pass conditions were written in that record before the first run.
"""
import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from erg import base_controller as bc  # noqa: E402
from erg.env import reached  # noqa: E402
from erg.servo import ServoParams  # noqa: E402
import evaluate_learning as ev  # noqa: E402
import stop_start  # noqa: E402

COMMANDS = [(0.05, 0.0, 0.0), (0.1, 0.0, 0.0), (0.1, 0.0, 0.3), (0.1, 0.0, -0.3), (0.0, 0.0, 0.0)]
INTEGRALS = [0.5, 1.0, 2.0]  # 1/s, fixed before the runs
NETWORKS = {"A": (0.0, 0, 0), "B": (0.1, 20000, 5000), "C": (0.3, 40000, 10000)}
# name: (yaw gain, yaw integral, randomised servos, set-up after the reset, link setting)
VARIANTS = {
    "as it is": (bc.YAW_GAIN, 0.0, True, None, None),
    "no feedback": (0.0, 0.0, True, None, None),
    "as it is, nominal servos": (bc.YAW_GAIN, 0.0, False, None, None),
    "no feedback, nominal servos": (0.0, 0.0, False, None, None),
    "no feedback, other diagonal first": (0.0, 0.0, True, "flip", None),
    "no feedback, nominal servos, other diagonal first": (0.0, 0.0, False, "flip", None),
    "no feedback, friction doubled": (0.0, 0.0, True, "friction", None),
    "gain 1.0": (1.0, 0.0, True, None, None),
    "gain 2.0": (2.0, 0.0, True, None, None),
    **{f"integral {g}": (bc.YAW_GAIN, g, True, None, None) for g in INTEGRALS},
    **{f"integral {g}, link {n}": (bc.YAW_GAIN, g, True, None, n) for g in INTEGRALS for n in ("B",)},
}


def _flip(e):
    e.phase = (e.phase + 0.5) % 1.0


def _friction(e):
    e.model.geom_friction[:, 0] *= 2.0


SETUPS = {None: None, "flip": _flip, "friction": _friction}


def walk(job) -> dict:
    name, command, seed = job
    gain, integral, randomize, setup, net = VARIANTS[name]
    kw = dict(zip(("loss", "lat_us", "jitter_us"), NETWORKS[net])) if net else None
    r = bc.run(command, seed=seed, seconds=ev.SECONDS, window=ev.WINDOW, servo=ServoParams(),
               randomize_servo=randomize, yaw_gain=gain, yaw_integral=integral, setup=SETUPS[setup], env_kw=kw)
    start = round(ev.WINDOW / bc.DT)
    return {"variant": name, "command": list(command), "seed": seed, "forward": r.forward, "sideways": r.sideways,
            "yaw_rate": r.yaw_rate, "fell": r.fell, "max_tilt_deg": r.max_tilt_deg, "torque_p95": r.torque_p95,
            "second_difference": float(np.abs(np.diff(r.targets[start:], 2, axis=0)).mean()),
            "reached": bool(command[0]) and reached((r.forward, r.sideways, r.yaw_rate), command, r.fell)}


def stop(job) -> dict:
    integral, net, seed, push = job
    r = stop_start.measure((None, seed, True, push, NETWORKS[net], integral))
    return {**r, "integral": integral, "network": net}


def mass_asymmetry() -> dict:
    """The model's own left-right asymmetry: the centre of mass's sideways offset standing, and the masses."""
    from erg import env as env_mod
    import mujoco

    e = env_mod.Env()
    e.reset(0, (0.0, 0.0, 0.0))
    mujoco.mj_forward(e.model, e.data)
    torso = e.model.body("torso").id
    com = e.data.subtree_com[torso] - e.data.xpos[torso]
    return {"com_forward_m": float(com[0]), "com_sideways_m": float(com[1]), "mass_kg": float(e.model.body_subtreemass[torso])}


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--workers", type=int, default=4)
    a = p.parse_args()
    walks = [(n, c, s) for n in VARIANTS for c in COMMANDS for s in ev.SEEDS]
    stops = [(g, n, s, push) for g in [0.0] + INTEGRALS for n in NETWORKS for s in ev.SEEDS for push in (0, 1, -1)]
    with ProcessPoolExecutor(a.workers) as pool:
        w = list(pool.map(walk, walks, chunksize=4))
        st = list(pool.map(stop, stops, chunksize=4))
    out = {"walks": w, "stops": st, "model": mass_asymmetry()}
    a.out.write_text(json.dumps(out))
    for n in VARIANTS:
        print(n)
        for c in COMMANDS:
            rows = [r for r in w if r["variant"] == n and tuple(r["command"]) == c]
            yaw = [r["yaw_rate"] for r in rows]
            print(f"  {c}: yaw {min(yaw):+.3f}..{max(yaw):+.3f} forward {min(r['forward'] for r in rows):.3f}.."
                  f"{max(r['forward'] for r in rows):.3f} reached {sum(r['reached'] for r in rows)}/5 "
                  f"fell {sum(r['fell'] for r in rows)} d2 {max(r['second_difference'] for r in rows):.5f}")
    print(out["model"])


if __name__ == "__main__":
    main()
