"""The yaw integral with gyroscope offsets the firmware did not remove (Issue #264, second part).

    uv run python scripts/yaw_offsets.py --out offsets.json [--workers 4]

The base controller alone, evaluation seeds 900001-900005, randomised servos, 60 s walks measured over 5-60 s (so
that integrals that drift apart have time to), at 0.10 m/s straight and with +0.3 and -0.3 rad/s. Variants of the
integral and offset patterns as in docs/design/2027-01-02-base-controller-yaw.md, written before the runs.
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

DPS = np.pi / 180.0
COMMANDS = [(0.1, 0.0, 0.0), (0.1, 0.0, 0.3), (0.1, 0.0, -0.3)]
SECONDS = 60.0
# name: (yaw integral 1/s, leak 1/s)
CONTROLLERS = {"as it is": (0.0, 0.0), "integral 0.5": (0.5, 0.0), "integral 0.5, decay 20 s": (0.5, 1.0 / 20.0),
               "integral 0.5, decay 5 s": (0.5, 1.0 / 5.0)}
# name: the four legs' offsets in degrees per second (order of robot.LEGS)
OFFSETS = {"none": (0, 0, 0, 0),
           **{f"all legs {b:+.1f}": (b, b, b, b) for b in (0.5, 1.0, 2.0, -1.0)},
           **{f"legs apart {x}": (x, -x, x, -x) for x in (0.05, 0.1, 0.2, 0.5, 1.0)},
           "one leg 1.0": (1.0, 0, 0, 0)}


def walk(job) -> dict:
    ctrl, pattern, command, seed = job
    gain, leak = CONTROLLERS[ctrl]
    r = bc.run(command, seed=seed, seconds=SECONDS, window=ev.WINDOW, servo=ServoParams(), randomize_servo=True,
               yaw_integral=gain, yaw_leak=leak, gyro_offset=np.array(OFFSETS[pattern]) * DPS)
    start = round(ev.WINDOW / bc.DT)
    last = round((SECONDS - 10.0) / bc.DT)
    return {"controller": ctrl, "offsets": pattern, "command": list(command), "seed": seed, "forward": r.forward,
            "sideways": r.sideways, "yaw_rate": r.yaw_rate, "fell": r.fell, "torque_p95": r.torque_p95,
            "second_difference": float(np.abs(np.diff(r.targets[start:], 2, axis=0)).mean()),
            "second_difference_last_10s": float(np.abs(np.diff(r.targets[last:], 2, axis=0)).mean()),
            "reached": reached((r.forward, r.sideways, r.yaw_rate), command, r.fell)}


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--workers", type=int, default=4)
    a = p.parse_args()
    jobs = [(c, o, cmd, s) for c in CONTROLLERS for o in OFFSETS for cmd in COMMANDS for s in ev.SEEDS]
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(walk, jobs, chunksize=4))
    a.out.write_text(json.dumps({"rows": rows}))
    ref = {(tuple(r["command"]), r["seed"]): r["second_difference"] for r in rows
           if r["controller"] == "as it is" and r["offsets"] == "none"}
    for c in CONTROLLERS:
        print(c)
        for o in OFFSETS:
            sel = [r for r in rows if r["controller"] == c and r["offsets"] == o]
            st = [r["yaw_rate"] for r in sel if r["command"][2] == 0]
            ratio = max(r["second_difference_last_10s"] / ref[(tuple(r["command"]), r["seed"])] for r in sel)
            print(f"  {o}: straight yaw {min(st):+.3f}..{max(st):+.3f} reached {sum(r['reached'] for r in sel)}/15 "
                  f"fell {sum(r['fell'] for r in sel)} roughness in the last 10 s {ratio:.2f} "
                  f"torque {max(r['torque_p95'] for r in sel):.2f}")


if __name__ == "__main__":
    main()
