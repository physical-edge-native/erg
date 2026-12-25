"""The one-leg check of milestone M4a (Issue #196): one leg in the air follows the trot's joint targets.

  simulate   the hanging leg in MuJoCo with the servo model; writes a CSV
  run        drive the real leg through the servo bus adapter (needs pyserial: `uv sync --extra bench`); writes a CSV
  compare    measured against simulated: P1 (RMS <= 0.05 rad per joint) and P2 (no servo error flag)
  plot       measured against simulated, per joint, as an SVG for the presentation (M8); --servo-model says which
             servo model the simulation used (assumed until the bench identification, M3b)

Examples (front-left leg, servo ids 1, 2, 3; zeros and signs from `scripts/servo_bench.py calibrate`):

  uv run python scripts/one_leg_check.py simulate --out sim.csv
  uv run python scripts/one_leg_check.py run --port COM3 --ids 1 2 3 --zero 2048 2048 2048 --sign 1 1 1 --out leg.csv
  uv run python scripts/one_leg_check.py compare leg.csv sim.csv
  uv run python scripts/one_leg_check.py plot leg.csv sim.csv --out leg.svg --servo-model assumed

Before `run`: the leg's cradle is clamped in a vice with the foot in the air, the bench supply is at 12.0 V with a
current limit of 1.0 A, nothing is within the leg's reach, and fingers stay off the push rod
(docs/assembly/2026-11-29-body-l1.md, stage 8.3). Written with an AI assistant; not yet run on a real leg.
"""

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from erg import one_leg  # noqa: E402
from erg.servo import ServoParams  # noqa: E402


def save(path: str, rows: np.ndarray, columns) -> None:
    np.savetxt(path, rows, delimiter=",", header=",".join(columns), comments="")


def load(path: str) -> tuple[np.ndarray, list[str]]:
    with open(path, encoding="utf-8") as f:
        columns = f.readline().strip().split(",")
    return np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2), columns


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    for name in ("simulate", "run"):
        c = sub.add_parser(name)
        c.add_argument("--leg", default="FL", choices=("FL", "FR", "HL", "HR"))
        c.add_argument("--speed", type=float, default=0.1, help="the trot's forward speed (m/s) for its targets")
        c.add_argument("--cycles", type=int, default=one_leg.CYCLES)
        c.add_argument("--out", required=True)
    r = sub.choices["run"]
    r.add_argument("--port", required=True)
    r.add_argument("--baud", type=int, default=1_000_000)
    r.add_argument("--ids", type=int, nargs=3, required=True, help="abduction, hip flexion, knee")
    r.add_argument("--zero", type=int, nargs=3, default=[2048, 2048, 2048])
    r.add_argument("--sign", type=int, nargs=3, default=[1, 1, 1], choices=(-1, 1))
    r.add_argument("--echo", action="store_true", help="the adapter returns its own transmission")
    c = sub.add_parser("compare")
    c.add_argument("measured")
    c.add_argument("simulated")
    c = sub.add_parser("plot")
    c.add_argument("measured")
    c.add_argument("simulated")
    c.add_argument("--out", required=True)
    c.add_argument("--servo-model", choices=("assumed", "identified"), required=True,
                   help="the servo model the simulation used")
    c.add_argument("--leg", default="FL", choices=("FL", "FR", "HL", "HR"))
    c.add_argument("--speed", type=float, default=0.1, help="the trot speed (m/s) of the targets")
    c.add_argument("--measured-label", default="real leg", help="what the measured file is, e.g. 'real leg, 6 V AA'")
    a = p.parse_args(argv)

    if a.cmd == "simulate":
        save(a.out, one_leg.simulate(a.leg, a.speed, a.cycles, ServoParams()), one_leg.COLUMNS)
        print(f"wrote {a.out}")
    elif a.cmd == "run":
        import serial

        port = serial.Serial(a.port, a.baud, timeout=0.02)
        joints = [one_leg.Joint(i, z, s) for i, z, s in zip(a.ids, a.zero, a.sign)]
        try:
            rows = one_leg.run(port, joints, a.leg, a.speed, a.cycles, echo=a.echo)
        finally:
            port.close()
        save(a.out, rows, one_leg.RUN_COLUMNS)
        print(f"wrote {a.out}")
    elif a.cmd == "plot":
        m, _ = load(a.measured)
        s, _ = load(a.simulated)
        title = (f"One-leg check, leg {a.leg} in the air, trot targets at {a.speed:g} m/s\nmeasured ({a.measured_label}) "
                 f"against simulated (MuJoCo, {a.servo_model} servo model)")
        Path(a.out).write_text(one_leg.plot_svg(m, s, title), encoding="utf-8")
        print(f"wrote {a.out}")
    else:
        m, cols = load(a.measured)
        s, _ = load(a.simulated)
        errors = m[:, [cols.index(f"error_{j}") for j in ("abd", "flex", "knee")]] if "error_abd" in cols else None
        res = one_leg.compare(m, s, errors)
        print("RMS (rad): abduction {:.4f}, hip flexion {:.4f}, knee {:.4f}".format(*res.rms))
        print(f"P1 (each <= {one_leg.P1_RMS} rad): {'pass' if res.p1 else 'FAIL'}")
        print(f"P2 (no servo error flag): {'pass' if res.p2 else 'FAIL'} ({res.errors} periods with a flag)")
        return 0 if res.p1 and res.p2 else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
