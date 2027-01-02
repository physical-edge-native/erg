"""The film's checks F1-F5 from the result files of the evaluation and of the stop-start check (Issue #260).

    uv run python scripts/film_report.py --walk results.json --stops stops-a.json stops-b.json [--reported stops-c.json]

`--walk`: scripts/evaluate_learning.py's result file. `--stops`: scripts/stop_start.py --standing result files, one
per network setting that is a condition; `--reported`: further settings that are reported only. The checks and the
rule by which an arm qualifies are those of docs/design/2027-01-02-film-blind-walk.md, written before the runs:

    F1  no fall: in the walking runs at the film's commands and at a zero command, and in every stop-start run,
        also with a push to each side while standing
    F2  speed: every film command reached by erg's walking target (erg.env.reached) in every walking run
    F3  stop: speed at rest at most stop_start.STOP_SPEED, and the stop distance at most STOP_DISTANCE
    F4  restart: forward speed within 20 % of the command over the last 5 s, within RESTART_TIME after the command
    F5  smooth: stop_start's T4 (joint targets' second difference at most 1.2 times the base controller's)

A policy qualifies when F1-F5 hold in the walking runs and under every `--stops` setting; a Structure-Native policy
also needs F1 with its global model absent. An arm (the run directories' names without the seed) qualifies when at
least 4 of its 5 seeds do.
"""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from erg.env import reached  # noqa: E402
import evaluate_learning as ev  # noqa: E402
import stop_start  # noqa: E402

FILM_COMMANDS = [(0.05, 0.0, 0.0), (0.1, 0.0, 0.0), (0.1, 0.0, 0.3), (0.1, 0.0, -0.3)]
STOP_DISTANCE = 0.02  # m
RESTART_TIME = 2.0  # s
MIN_SEEDS = 4


def walk_checks(rows: list) -> dict:
    film = [r for r in rows if tuple(r["command"]) in FILM_COMMANDS]
    still = [r for r in rows if tuple(r["command"]) == ev.STAND]
    return {"F1": all(not r["fell"] for r in film + still),
            "F2": bool(film) and all(reached((r["forward"], r["sideways"], r["yaw_rate"]), r["command"], r["fell"])
                                     for r in film)}


def stop_checks(rows: list, pushed: list, base: dict) -> dict:
    return {"F1": all(not r["fell"] for r in rows + pushed),
            "F3": all(r["stopped_speed"] <= stop_start.STOP_SPEED and r["stop_distance"] <= STOP_DISTANCE
                      for r in rows),
            "F4": all(abs(r["restart_forward"] - stop_start.SPEED) <= 0.2 * stop_start.SPEED
                      and r["restart_time"] is not None and r["restart_time"] <= RESTART_TIME for r in rows),
            "F5": all(r["second_difference"] <= ev.SMOOTH_FACTOR * base[r["seed"]] for r in rows)}


def of(rows: list, policy: str) -> list:
    return [r for r in rows if r["policy"] == policy]


def report(walk: dict, stops: list, reported: list) -> dict:
    names = sorted({r["policy"] for r in walk["rows"]} - {"base"})
    out = {"policies": {}, "arms": {}}
    for name in names + ["base"]:
        res = {"walk": walk_checks(of(walk["rows"], name))}
        for kind, files in (("stops", stops), ("reported", reported)):
            res[kind] = []
            for s in files:
                base = {r["seed"]: r["second_difference"] for r in of(s["rows"], "base")}
                rows = of(s["rows"], name)
                c = stop_checks(rows, of(s["pushed"], name), base)
                res[kind].append({"network": s.get("network"), "pass": c,
                                  "stop_distance_max": max(r["stop_distance"] for r in rows),
                                  "restart_time_max": max((r["restart_time"] or float("inf")) for r in rows)})
        res["qualifies"] = all(res["walk"].values()) and all(all(s["pass"].values()) for s in res["stops"])
        out["policies"][name] = res
    for name in names:
        if name.endswith(ev.NO_GLOBAL):
            continue
        res = out["policies"][name]
        absent = out["policies"].get(name + ev.NO_GLOBAL)
        if absent is not None:  # a Structure-Native policy: no fall with the global model absent
            res["no_global_F1"] = absent["walk"]["F1"] and all(s["pass"]["F1"] for s in absent["stops"])
            res["qualifies"] = res["qualifies"] and res["no_global_F1"]
        arm = Path(name).name.rsplit("-", 1)[0]
        out["arms"].setdefault(arm, []).append(res["qualifies"])
    out["arms"] = {a: {"seeds": len(q), "qualify": sum(q), "arm_qualifies": sum(q) >= MIN_SEEDS}
                   for a, q in out["arms"].items()}
    return out


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--walk", type=Path, required=True)
    p.add_argument("--stops", type=Path, nargs="+", required=True)
    p.add_argument("--reported", type=Path, nargs="*", default=[])
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    load = lambda f: json.loads(f.read_text())  # noqa: E731
    out = report(load(a.walk), [load(f) for f in a.stops], [load(f) for f in a.reported])
    for name, res in out["policies"].items():
        parts = ["walk " + " ".join(f"{k}:{'pass' if v else 'FAIL'}" for k, v in res["walk"].items())]
        for kind in ("stops", "reported"):
            for s in res[kind]:
                parts.append(f"{kind} {s['network']} " + " ".join(f"{k}:{'pass' if v else 'FAIL'}"
                             for k, v in s["pass"].items()) + f" stop<={s['stop_distance_max']:.3f} m"
                             f" restart<={s['restart_time_max']:.1f} s")
        print(Path(name).name, "QUALIFIES" if res["qualifies"] else "does not qualify", "|", " | ".join(parts))
    for arm, r in out["arms"].items():
        print(f"arm {arm}: {r['qualify']} of {r['seeds']} seeds qualify ->",
              "qualifies" if r["arm_qualifies"] else "does not qualify")
    if a.out:
        a.out.write_text(json.dumps(out, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
