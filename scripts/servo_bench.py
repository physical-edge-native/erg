"""Servo bench (Issue #88): run the step and chirp tests on one servo, log them to CSV, and fit the servo model.

The plan and the operator's guide are in docs/design/2026-11-27-servo-model.md. Commands:

  run      drive a real servo through a serial bus adapter (needs pyserial: `uv sync --extra bench`)
             uv run python scripts/servo_bench.py run --port PORT --out log.csv [--schedule full|short]
                 [--load-mass 0.3 --arm-length 0.15 --arm-mass 0.03] [--id 1] [--baud 1000000] [--echo]
  fit      fit the servo model to one or more logs (each with its rig in its header)
             uv run python scripts/servo_bench.py fit log1.csv [log2.csv ...] [--out fit.json] [--with-rate-limit]
           --with-rate-limit also fits a limit on the servo's internal target speed (Issue #215)
  validate check the fitted model on held-out logs, logs that the fit did not use (M3b, Issue #213): position RMS
           <= 0.03 rad per log, start of motion within 1 sample; refuses a log whose hash is in fit.json
             uv run python scripts/servo_bench.py validate fit.json held_out1.csv [held_out2.csv ...] [--out val.json]
  spreads  the training randomisation ranges from the fits, by the rule decided on PR #212 (Issue #221); writes a
           servo model file for train.py and evaluate_learning.py --servo-params
             uv run python scripts/servo_bench.py spreads --main fit.json --other-half fit-runs2.json
                 --servos fit.json fit-servo2.json fit-servo3.json --out servo-model.json
  dry-run  the same run and fit against a simulated servo with known parameters (no hardware; run in CI);
           then validates the fit on a second simulated log (another load and seed; must pass) and on a log of a
           servo outside the model's structure (a rate-limited internal target; must fail).
           Exits with 1 if the fit misses the known parameters by more than erg.bench.FIT_TOLERANCE, or if either
           validation gives the wrong verdict
             uv run python scripts/servo_bench.py dry-run [--out-dir DIR]

Setup for assembly (Issue #121, erg/servo_setup.py); each takes --port PORT [--baud 1000000] [--echo], or --sim to
try it on a simulated servo (id --sim-id, default 1) without hardware:
  setup       ONE command per servo, with ONE servo on the bus, horn off: check it, give it its joint's id, move it
              to the middle and either side, torque off, and add a line to the result file (Issue #240):
                setup --joint FL_hip_abd [--results servo_setup_results.csv]   (or --joint spare13 / spare14)
  gains       read the position loop's P, D and I registers, or set some of them (EEPROM; a few times, not in a
              loop; Issue #256, for the L5 note's bench-day rule):   gains --id 1   or   gains --id 1 --p 22
  scan        list the ids that answer:                      scan [--first 0 --last 253]
  set-id      give a servo a new id (one servo on the bus):  set-id --old 1 --new 7   or   set-id --old 1 --joint FR_knee
  centre      torque on, move to the middle (2048) slowly:   centre --id 7
  move        torque on, move slowly to a position (1024-3072 steps, the middle +-90 degrees): move --id 7 --to 1536
  torque-off  let the servo turn freely:                     torque-off --id 7
  read        position, speed, load, voltage, temperature:   read --id 7 [--id 8 ...]
  calibrate   zero and sign of one leg's three joints from two known poses, printed as menuconfig lines:
                calibrate --leg FL --pose-a 0,0,-1.5 --pose-b 0.5,0.8,-0.5
              (angles in radians, in the order hip_abd, hip_flex, knee; the leg is held in pose A, Enter, then pose B,
              Enter, with the torque off)
"""

import argparse
import dataclasses
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from erg import bench, servo_setup  # noqa: E402


def _rig(args) -> bench.Rig:
    return bench.Rig(arm_mass=args.arm_mass, arm_length=args.arm_length, load_mass=args.load_mass)


def _report(result: bench.FitResult) -> dict:
    p = dataclasses.asdict(result.params)
    print("fitted servo model:")
    for k in ("delay", *bench.FITTED, "target_rate"):
        if p[k] is not None:
            print(f"  {k:14s} {p[k]:.5g}")
    print(f"  rms error: position {result.rms_position:.3g} rad, speed {result.rms_speed:.3g} rad/s; "
          f"load reading / simulated drive torque: {result.load_scale:.3f}")
    return {"params": p, "cost": result.cost, "rms_position": result.rms_position, "rms_speed": result.rms_speed,
            "load_scale": result.load_scale}


def cmd_run(args) -> int:
    try:
        import serial  # pyserial
    except ImportError:
        print("pyserial is missing: uv sync --extra bench", file=sys.stderr)
        return 2
    port = serial.Serial(args.port, args.baud, timeout=0.02)
    limits = bench.Limits(angle=args.max_angle, max_temperature=args.max_temperature, min_voltage=args.min_voltage,
                          max_current=args.max_current)
    try:
        rows = bench.Bench(port, args.id, args.zero, args.echo).run(bench.schedule(args.schedule), limits=limits)
    finally:
        port.close()
    bench.write_csv(args.out, rows, _rig(args), {"servo_id": args.id, "schedule": args.schedule})
    print(f"{len(rows)} rows written to {args.out}")
    return 0


def cmd_fit(args) -> int:
    logs = []
    for path in args.logs:
        cols, rig, _ = bench.read_csv(path)
        logs.append((cols, rig))
    out = _report(bench.fit(logs, rate_limit=args.with_rate_limit))
    out["logs"] = [{"path": str(p), "sha256": bench.sha256(p)} for p in args.logs]
    if args.out:
        Path(args.out).write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    return 0


def _validation_report(path, v: bench.Validation) -> dict:
    ok = v.passed_rms and v.passed_start
    kinds = ", ".join(f"{k} {r:.4f}" for k, r in v.rms_by_kind.items())
    print(f"{path}: position RMS {v.rms:.4f} rad (<= {bench.VALIDATION_RMS}: {'pass' if v.passed_rms else 'FAIL'}); "
          f"by segment: {kinds}")
    print(f"  start of motion, simulated minus measured (samples): {v.start_differences} "
          f"(within {bench.START_SAMPLES}: {'pass' if v.passed_start else 'FAIL'})")
    return {"path": str(path), "rms": v.rms, "rms_by_kind": v.rms_by_kind, "start_differences": v.start_differences,
            "passed_rms": v.passed_rms, "passed_start": v.passed_start, "passed": ok}


def cmd_validate(args) -> int:
    fitted = json.loads(Path(args.fit).read_text(encoding="utf-8"))
    used = {lg["sha256"] for lg in fitted.get("logs", [])}
    if not used:
        print(f"{args.fit} lists no fitted logs (made before Issue #213?): cannot check that the logs are held out",
              file=sys.stderr)
        return 2
    p = fitted["params"]
    params = bench.ServoParams(**{k: tuple(v) if isinstance(v, list) else v for k, v in p.items()})
    out = {"fit": str(args.fit), "fit_sha256": bench.sha256(args.fit), "logs": []}
    for path in args.logs:
        h = bench.sha256(path)
        if h in used:
            print(f"{path} was used in the fit: it is not a held-out log", file=sys.stderr)
            return 2
        cols, rig, _ = bench.read_csv(path)
        out["logs"].append({**_validation_report(path, bench.validate(params, cols, rig)), "sha256": h})
    out["passed"] = all(lg["passed"] for lg in out["logs"])
    print(f"M3b validation: {'pass' if out['passed'] else 'FAIL'}")
    if args.out:
        Path(args.out).write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    return 0 if out["passed"] else 1


def cmd_spreads(args) -> int:
    def load(path):
        return json.loads(Path(path).read_text(encoding="utf-8"))

    out = bench.spreads_from_fits(load(args.main), load(args.other_half), [load(f) for f in args.servos])
    out["inputs"] = {"main": {"path": str(args.main), "sha256": bench.sha256(args.main)},
                     "other_half": {"path": str(args.other_half), "sha256": bench.sha256(args.other_half)},
                     "servos": [{"path": str(f), "sha256": bench.sha256(f)} for f in args.servos]}
    bench.ServoParams.from_dict({**out["params"], "spreads": out["spreads"]})  # the file must load
    for k, row in out["derivation"]["parameters"].items():
        print(f"  {k:14s} fitted {row['fitted']:.5g}: spread {row.get('spread', 0.0):.3f} {row.get('note', '')}")
    Path(args.out).write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {args.out}")
    return 0


def cmd_dry_run(args) -> int:
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    rig = bench.Rig()
    port = bench.SimServoPort(bench.DRY_RUN_TRUTH, rig, seed=0)
    rows = bench.Bench(port).run(bench.schedule("short"))
    log_path = out_dir / "servo_bench_dry_run.csv"
    bench.write_csv(log_path, rows, rig, {"servo_id": 1, "schedule": "short", "simulated": True})
    print(f"{len(rows)} rows written to {log_path}")
    cols, rig2, _ = bench.read_csv(log_path)
    result = bench.fit([(cols, rig2)], log=lambda s: None)
    out = _report(result)
    out["logs"] = [{"path": str(log_path), "sha256": bench.sha256(log_path)}]
    check = bench.within_tolerance(result.params, bench.DRY_RUN_TRUTH)
    out["check"] = {k: {"fitted": a, "truth": b, "ok": ok} for k, (a, b, ok) in check.items()}
    (out_dir / "servo_bench_dry_run.json").write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    for k, (a, b, ok) in check.items():
        print(f"  {k:14s} fitted {a:.5g}, truth {b:.5g}: {'ok' if ok else 'OUTSIDE THE TOLERANCE'}")
    # validation on held-out logs: a second load and seed (must pass), and a servo outside the model (must fail)
    rig_b = bench.Rig(load_mass=DRY_RUN_HELD_OUT_LOAD)
    rows_b = bench.Bench(bench.SimServoPort(bench.DRY_RUN_TRUTH, rig_b, seed=1)).run(bench.schedule("short"))
    held_out = out_dir / "servo_bench_dry_run_held_out.csv"
    bench.write_csv(held_out, rows_b, rig_b, {"servo_id": 1, "schedule": "short", "simulated": True})
    cols_b, rig_b2, _ = bench.read_csv(held_out)
    good = _validation_report(held_out, bench.validate(result.params, cols_b, rig_b2))
    wrong = bench.rate_limited_log(cols_b, rig_b2, bench.DRY_RUN_TRUTH, DRY_RUN_RATE_LIMIT)
    bad = _validation_report(f"{held_out} with a rate-limited target ({DRY_RUN_RATE_LIMIT} rad/s)",
                             bench.validate(result.params, wrong, rig_b2))
    out["validation"] = {"held_out": good, "wrong_structure": bad}
    (out_dir / "servo_bench_dry_run.json").write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    verdicts = good["passed"] and not bad["passed"]
    print(f"validation verdicts: held-out {'pass' if good['passed'] else 'FAIL'} (expected pass), wrong structure "
          f"{'pass' if bad['passed'] else 'FAIL'} (expected FAIL)")
    return 0 if all(ok for _, _, ok in check.values()) and verdicts else 1


# The dry run's held-out log: another load than the fitted log's (bench.Rig's 0.3 kg), as M3b fits and validates
# at two loads. The wrong structure: an internal target limited to 4 rad/s, near BAM's STS3215 value (about 5 rad/s,
# docs/research/2026-11-29-bam-sts3215.md); in the trials of Issue #213 the fit's held-out RMS was 0.0005 rad on the
# right structure and 0.047 rad on this one.
DRY_RUN_HELD_OUT_LOAD = 0.1  # kg
DRY_RUN_RATE_LIMIT = 4.0  # rad/s


def _setup_port(args):
    if args.sim:
        return bench.SimServoPort(bench.ServoParams(), servo_id=args.sim_id)
    if not args.port:
        raise SystemExit("give --port PORT (or --sim)")
    try:
        import serial  # pyserial
    except ImportError:
        raise SystemExit("pyserial is missing: uv sync --extra bench")
    return serial.Serial(args.port, args.baud, timeout=0.02)


def _setup(fn):
    def run(args) -> int:
        port = _setup_port(args)
        try:
            return fn(args, port)
        except (bench.BenchError, ValueError) as e:
            print(f"error: {e}", file=sys.stderr)
            return 1
        finally:
            port.close()
    return run


@_setup
def cmd_setup(args, port) -> int:
    import csv

    row = servo_setup.setup_one(port, args.joint, echo=args.echo)
    path = Path(args.results)
    new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=servo_setup.RESULT_COLUMNS)
        if new:
            w.writeheader()
        w.writerow(row)
    print(f"{args.joint}: id {row['id_before']} -> {row['id_after']}, {row['voltage_v']} V, {row['temperature_c']} C, "
          f"moved to {row['positions']}: {'OK' if row['ok'] == 'yes' else 'NOT OK: ' + row['note']}")
    print(f"written to {path}. Next: unplug this servo, label it {args.joint}, plug in the next one.")
    return 0 if row["ok"] == "yes" else 1


@_setup
def cmd_gains(args, port) -> int:
    values = {k: getattr(args, k) for k in servo_setup.GAIN_NAMES if getattr(args, k) is not None}
    before = servo_setup.gains(port, args.id, echo=args.echo)
    after = servo_setup.set_gains(port, args.id, echo=args.echo, **values) if values else before
    fmt = lambda g: " ".join(f"{k.upper()} {g[k]}" for k in servo_setup.GAIN_NAMES)  # noqa: E731
    print(f"servo {args.id}: {fmt(before)}" + (f" -> {fmt(after)} (kept after power-off)" if values else ""))
    return 0


@_setup
def cmd_scan(args, port) -> int:
    found = servo_setup.scan(port, range(args.first, args.last + 1), echo=args.echo)
    print("ids answering:", " ".join(map(str, found)) if found else "none")
    return 0 if found else 1


@_setup
def cmd_set_id(args, port) -> int:
    new = servo_setup.servo_id(args.joint) if args.joint else args.new
    if new is None:
        raise ValueError("give --new ID or --joint NAME")
    servo_setup.set_id(port, args.old, new, echo=args.echo)
    print(f"servo {args.old} now answers to id {new}" + (f" ({args.joint})" if args.joint else ""))
    return 0


@_setup
def cmd_centre(args, port) -> int:
    pos = servo_setup.centre(port, args.id, echo=args.echo)
    print(f"servo {args.id} at {pos} (middle {servo_setup.MIDDLE}); torque on: fit the horn now")
    return 0


@_setup
def cmd_move(args, port) -> int:
    lo, hi = servo_setup.MOVE_RANGE
    if not lo <= args.to <= hi:
        raise ValueError(f"--to must be within {lo}-{hi} steps")
    pos = servo_setup.move(port, args.id, args.to, echo=args.echo)
    print(f"servo {args.id} at {pos} (goal {args.to})")
    return 0


@_setup
def cmd_torque_off(args, port) -> int:
    servo_setup.torque_off(port, args.id, echo=args.echo)
    print(f"servo {args.id}: torque off")
    return 0


@_setup
def cmd_read(args, port) -> int:
    for i in args.id:
        s = servo_setup.read(port, i, echo=args.echo)
        ma = s.current * servo_setup.sts.CURRENT_PER_UNIT * 1000
        print(f"servo {i}: position {s.position}, speed {s.speed}, load {s.load}, voltage {s.voltage / 10:.1f} V, "
              f"temperature {s.temperature} C, current {ma:.0f} mA, error bits {s.error:#04x}")
    return 0


def _pose(text: str) -> list[float]:
    v = [float(x) for x in text.split(",")]
    if len(v) != 3:
        raise ValueError("a pose is three angles: hip_abd,hip_flex,knee")
    return v


@_setup
def cmd_calibrate(args, port) -> int:
    joints = servo_setup.leg_joints(args.leg)
    pose_a, pose_b = _pose(args.pose_a), _pose(args.pose_b)
    for j in joints:
        servo_setup.torque_off(port, servo_setup.servo_id(j), echo=args.echo)
    readings = []
    for name, pose in (("A", pose_a), ("B", pose_b)):
        input(f"hold leg {args.leg} in pose {name} {pose} (rad), then press Enter ")
        readings.append([servo_setup.read(port, servo_setup.servo_id(j), echo=args.echo).position for j in joints])
    cals = {j: servo_setup.calibrate(readings[0][k], pose_a[k], readings[1][k], pose_b[k])
            for k, j in enumerate(joints)}
    print("\n".join(servo_setup.menuconfig_lines(args.leg, cals)))
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run", help="drive a real servo")
    r.add_argument("--port", required=True, help="serial port of the bus adapter (e.g. COM5 or /dev/ttyUSB0)")
    r.add_argument("--baud", type=int, default=1_000_000)
    r.add_argument("--id", type=int, default=1)
    r.add_argument("--zero", type=int, default=2048, help="servo steps at the arm's hanging position")
    r.add_argument("--echo", action="store_true", help="the adapter hears its own transmission")
    r.add_argument("--schedule", choices=("full", "short"), default="full")
    r.add_argument("--out", required=True)
    defaults = bench.Rig()
    r.add_argument("--arm-mass", type=float, default=defaults.arm_mass, help="kg")
    r.add_argument("--arm-length", type=float, default=defaults.arm_length, help="m, shaft to the load")
    r.add_argument("--load-mass", type=float, default=defaults.load_mass, help="kg")
    lim = bench.Limits()
    r.add_argument("--max-angle", type=float, default=lim.angle, help="rad from the hanging position")
    r.add_argument("--max-temperature", type=int, default=lim.max_temperature, help="C")
    r.add_argument("--min-voltage", type=float, default=lim.min_voltage, help="V")
    r.add_argument("--max-current", type=float, default=lim.max_current, help="A")
    f = sub.add_parser("fit", help="fit the servo model to logs")
    f.add_argument("logs", nargs="+")
    f.add_argument("--out")
    f.add_argument("--with-rate-limit", action="store_true",
                   help="also fit a limit on the servo's internal target speed (ServoParams.target_rate, Issue #215)")
    v = sub.add_parser("validate", help="check a fit on held-out logs (M3b)")
    v.add_argument("fit")
    v.add_argument("logs", nargs="+")
    v.add_argument("--out")
    sp = sub.add_parser("spreads", help="randomisation ranges from the fits (a servo model file)")
    sp.add_argument("--main", required=True, help="the fit used for training (servo 1, runs 1)")
    sp.add_argument("--other-half", required=True, help="the same servo's fit on its other runs (runs 2)")
    sp.add_argument("--servos", nargs="+", required=True, help="one fit per servo (three by the plan)")
    sp.add_argument("--out", required=True)
    d = sub.add_parser("dry-run", help="run and fit against a simulated servo")
    d.add_argument("--out-dir", default="target/servo_bench")
    setup = {}
    for name, help_ in (("gains", "read or set the servo's P, D and I registers"), ("setup", "set up one servo for a joint and write the result (one servo on the bus)"),
                        ("scan", "list the servo ids that answer"), ("set-id", "give a servo a new id"),
                        ("centre", "move a servo to its middle position"), ("move", "move a servo slowly to a position"), ("torque-off", "switch a servo's torque off"),
                        ("read", "read servos"), ("calibrate", "zero and sign of one leg's joints, for menuconfig")):
        c = sub.add_parser(name, help=help_)
        c.add_argument("--port", help="serial port of the bus adapter (e.g. COM5 or /dev/ttyUSB0)")
        c.add_argument("--baud", type=int, default=1_000_000)
        c.add_argument("--echo", action="store_true", help="the adapter hears its own transmission")
        c.add_argument("--sim", action="store_true", help="a simulated servo instead of a port (no hardware)")
        c.add_argument("--sim-id", type=int, default=1, help="the simulated servo's id")
        setup[name] = c
    setup["setup"].add_argument("--joint", required=True,
                                choices=[*servo_setup.robot.JOINT_NAMES, "spare13", "spare14"])
    setup["setup"].add_argument("--results", default="servo_setup_results.csv", help="CSV file a line is added to")
    setup["gains"].add_argument("--id", type=int, required=True)
    for k in servo_setup.GAIN_NAMES:
        setup["gains"].add_argument(f"--{k}", type=int, help=f"new {k.upper()} register value (0-254)")
    setup["scan"].add_argument("--first", type=int, default=0)
    setup["scan"].add_argument("--last", type=int, default=253)
    setup["set-id"].add_argument("--old", type=int, default=1)
    setup["set-id"].add_argument("--new", type=int)
    setup["set-id"].add_argument("--joint", choices=servo_setup.robot.JOINT_NAMES, help="the id of this joint (1-12)")
    setup["centre"].add_argument("--id", type=int, required=True)
    setup["move"].add_argument("--id", type=int, required=True)
    setup["move"].add_argument("--to", type=int, required=True, help="goal position in steps (1024-3072)")
    setup["torque-off"].add_argument("--id", type=int, required=True)
    setup["read"].add_argument("--id", type=int, action="append", required=True)
    setup["calibrate"].add_argument("--leg", required=True, choices=servo_setup.robot.LEGS)
    setup["calibrate"].add_argument("--pose-a", required=True, help="hip_abd,hip_flex,knee in rad")
    setup["calibrate"].add_argument("--pose-b", required=True, help="hip_abd,hip_flex,knee in rad")
    args = ap.parse_args()
    return {"run": cmd_run, "fit": cmd_fit, "validate": cmd_validate, "spreads": cmd_spreads, "dry-run": cmd_dry_run, "scan": cmd_scan, "set-id": cmd_set_id,
            "centre": cmd_centre, "move": cmd_move, "torque-off": cmd_torque_off, "read": cmd_read,
            "calibrate": cmd_calibrate, "setup": cmd_setup, "gains": cmd_gains}[args.command](args)



if __name__ == "__main__":
    sys.exit(main())
