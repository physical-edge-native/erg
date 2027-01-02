"""The M7a table (Issue #199; erg#109, option A): both forms walk in simulation with the servo model.

    uv run python scripts/m7a_report.py results.json [--markdown table.md]

`results.json` is the output of `scripts/evaluate_learning.py` for the trained runs (each run directory holds the
run.json written by `scripts/train.py`, which names its form and seed). The pass condition was fixed before any run
(#109): for each form, L1-L3 of #82 hold on at least MIN_SEEDS of the training seeds at 2 M steps. L4 (smoothness)
and L5 (torque margin) are reported with their values, not as conditions for "walks"; so is the base controller
alone. Which form is better is not a pass condition.

Written with an AI assistant.
"""

import argparse
import json
import sys
from pathlib import Path

MIN_SEEDS = 4  # of 5 (#109, M7a)
WALK = ("L1", "L2", "L3")
COMMAND = "(0.1, 0.0, 0.0)"  # where L4 and L5 are measured


def run_info(name: str) -> tuple[str, int, int]:
    """(form, seed, steps) from a run directory's run.json; ("?", -1, 0) if it cannot be read."""
    try:
        absent = name.endswith("|no-global")  # a Structure-Native run evaluated with its global model absent (#228)
        info = json.loads((Path(name.removesuffix("|no-global")) / "run.json").read_text())
        form = info["config"]["form"] + (", global model absent" if absent else "")
        return form, int(info["config"]["seed"]), int(info.get("steps_asked", 0))
    except (OSError, KeyError, ValueError):
        return "?", -1, 0


def table(report: dict) -> tuple[list[str], dict]:
    """Markdown lines of the M7a table, and per form {"seeds", "walking", "pass"}."""
    pol = report["policies"]
    base = pol["base"]["summary"][COMMAND]
    lines = ["| Form | Seed | L1 | L2 | L3 | L4 | L5 | Torque p95 at 0.1 m/s | Second difference at 0.1 m/s |",
             "|---|---|---|---|---|---|---|---|---|"]

    def row(form, seed, p):
        s = p["summary"][COMMAND]
        marks = " | ".join("pass" if p["pass"][k] else "**fail**" for k in ("L1", "L2", "L3", "L4", "L5"))
        return (f"| {form} | {seed} | {marks} | {s['torque_p95'][0]:.2f}–{s['torque_p95'][1]:.2f} | "
                f"{s['second_difference'][0]:.4f}–{s['second_difference'][1]:.4f} |")

    lines.append(row("base controller", "—", pol["base"]))
    result = {}
    runs = sorted((run_info(n) + (n,) for n in pol if n != "base"), key=lambda r: (r[0], r[1]))
    for form, seed, _, name in runs:
        lines.append(row(form, seed, pol[name]))
        r = result.setdefault(form, {"seeds": 0, "walking": 0})
        r["seeds"] += 1
        r["walking"] += all(pol[name]["pass"][k] for k in WALK)
    for r in result.values():
        r["pass"] = r["walking"] >= MIN_SEEDS
    lines.append("")
    for form, r in sorted(result.items()):
        lines.append(f"- {form}: L1–L3 on {r['walking']} of {r['seeds']} seeds; M7a (at least {MIN_SEEDS}): "
                     f"{'pass' if r['pass'] else 'not met'}")
    for form, seed, _, name in runs:  # standing still at a zero command (reported; evaluate_learning.py since #228)
        st = pol[name].get("stand")
        if st:
            lines.append(f"- {form} seed {seed} at a zero command: falls {st['falls']}, speed up to "
                         f"{st['max_speed']:.3f} m/s, turning up to {st['max_yaw_rate']:.3f} rad/s")
    lines.append(f"- base controller alone at 0.1 m/s: torque p95 {base['torque_p95'][0]:.2f}–{base['torque_p95'][1]:.2f}")
    return lines, result


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("results", type=Path)
    p.add_argument("--markdown", type=Path)
    a = p.parse_args(argv)
    lines, result = table(json.loads(a.results.read_text()))
    print("\n".join(lines))
    if a.markdown:
        a.markdown.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0 if result and all(r["pass"] for r in result.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
