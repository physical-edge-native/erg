"""Tables of the ablation study of Issue #226 from the runs' RESULT lines.

    uv run python scripts/walk_ablation_report.py results.jsonl [--markdown out.md] [--svg curves.svg]

results.jsonl holds the "RESULT {json}" lines printed by `python -m erg.walk.arms run` (with or without a prefix),
one per arm, seed and stage. Printed: per arm and stage, the seeds that reached Q on the training metrics and those
that meet the same bounds without exploration noise, the ranges over the seeds of the final errors, and whether an
arm differs from its reference (ranges over the seeds that do not overlap). Also per run: steps to Q, falls by cause
and the gait diagram. The SVG shows the linear-velocity error against environment steps, one line per run.

Written with an AI assistant.
"""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from erg.env import reached  # noqa: E402
from erg.walk import arms  # noqa: E402

REFERENCE = {"P64": "P0", "P256": "P0", "W32": "P0", "W256": "P256", "L32": "P0", "D32": "P0", "N1": "P0",
             "N2": "N1", "N4": "N1", "ND": "N1", "NG": "N1", "P0": "C0", "R": "C0", "XW": "W256", "XP": "P0"}
# further pairs of the diagnostics: what a leg's own view costs without the sampled message values
EXTRA_PAIRS = [("XP", "XW"), ("XW", "C0"), ("N4", "C0"), ("NG", "C0"), ("C0L", "C0")]
MIN_SEEDS = 4
MEASURES = ("lin_vel_err", "yaw_rate_err", "fall_rate")


def load(path: Path) -> list[dict]:
    rows = {}
    for line in path.read_text().splitlines():
        i = line.find("RESULT {")
        if i >= 0:
            r = json.loads(line[i + 7:])
            rows[r["arm"], r["seed"], r["stage"]] = r  # a later line for the same run replaces an earlier one
    return list(rows.values())


def eval_ok(r: dict) -> bool:
    e = r["eval"]
    return (e["lin_vel_err"] is not None and e["lin_vel_err"] <= arms.Q_BOUNDS["lin_vel_err"]
            and e["yaw_rate_err"] <= arms.Q_BOUNDS["yaw_rate_err"] and e["falls"] == 0)


def walks(r: dict) -> bool:
    """erg's own walking target (derived from neither form): every evaluation command reached without a fall."""
    return all(reached(c["measured"], c["command"], fell=sum(c["falls"].values()) > 0) for c in r["eval"]["commands"])


def span(rs: list[dict], key: str) -> tuple[float, float]:
    v = [r["end"][key] for r in rs]
    return min(v), max(v)


def differ(a: tuple, b: tuple) -> str:
    return "lower" if a[1] < b[0] else "higher" if a[0] > b[1] else "no difference shown"


def report(rows: list[dict]) -> list[str]:
    groups = {}
    for r in rows:
        groups.setdefault((r["arm"], r["stage"]), []).append(r)
    order = [a for a in arms.ALL if any(k[0] == a for k in groups)]
    lines = ["| Arm | Steps | Parameters per leg (global) | Seeds | Reached Q (training) | Meets the bounds without "
             "noise | Walks (erg's walking target) | Linear error (m/s) | Yaw error (rad/s) | Fall rate | Reaches Q | Walks |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for arm in order:
        for stage in sorted(s for a, s in groups if a == arm):
            rs = sorted(groups[arm, stage], key=lambda r: r["seed"])
            q = [r["seed"] for r in rs if r["q"]]
            e = [r["seed"] for r in rs if eval_ok(r)]
            sz = rs[0]["sizes"]
            size = (f"{sz['per_leg_params']:,}" + (f" ({sz['global_params']:,})" if sz["global_params"] else "")
                    if sz["per_leg_params"] else f"whole body {sz['robot_distinct_params']:,}")
            spans = " | ".join("{:.3f}–{:.3f}".format(*span(rs, k)) for k in MEASURES)
            wk = [r["seed"] for r in rs if walks(r)]
            verdict = "yes" if len(q) >= MIN_SEEDS else "no" if len(rs) >= 5 else "seeds missing"
            verdict += " | " + ("yes" if len(wk) >= MIN_SEEDS else "no" if len(rs) >= 5 else "seeds missing")
            lines.append(f"| {arm} | {rs[0]['env_steps'] / 1e6:.0f} M | {size} | {len(rs)} | {len(q)} of {len(rs)} | "
                         f"{len(e)} of {len(rs)} | {len(wk)} of {len(rs)} | {spans} | {verdict} |")
    lines += ["", "Against the reference arm (ranges over the seeds of the last 20 updates; 5 seeds each needed):", ""]
    for arm in order:
        ref = REFERENCE.get(arm)
        if ref and (arm, 1) in groups and (ref, 1) in groups:
            a, b = groups[arm, 1], groups[ref, 1]
            if len(a) >= 5 and len(b) >= 5:
                lines.append(f"- {arm} against {ref}: " + "; ".join(
                    f"{k} {differ(span(a, k), span(b, k))}" for k in MEASURES))
    for arm, ref in EXTRA_PAIRS:
        a, b = groups.get((arm, 1), []), groups.get((ref, 1), [])
        if len(a) >= 5 and len(b) >= 5:
            lines.append(f"- {arm} against {ref}: " + "; ".join(
                f"{k} {differ(span(a, k), span(b, k))}" for k in MEASURES))
    terms = sorted({t for r in rows if r["curve"] for t in r["curve"][-1].get("terms", {})})
    if terms:
        lines += ["", "Reward per step by term at the end of training (mean over the seeds; x 1000):", "",
                  "| Arm | Steps | " + " | ".join(terms) + " |", "|---|---|" + "---|" * len(terms)]
        for arm in order:
            for stage in sorted(s for a, s in groups if a == arm):
                rs = [r for r in groups[arm, stage] if r["curve"]]
                cells = [f"{1000 * sum(r['curve'][-1]['terms'].get(t, 0.0) for r in rs) / max(len(rs), 1):.2f}"
                         for t in terms]
                lines.append(f"| {arm} | {groups[arm, stage][0]['env_steps'] / 1e6:.0f} M | " + " | ".join(cells) + " |")
    lines += ["", "Per run:", "", "| Arm | Seed | Steps | Steps to Q | Without noise: linear, yaw error; falls by tilt, "
              "by a body on the floor | Commands reached | CPU h |", "|---|---|---|---|---|---|---|"]
    for r in sorted(rows, key=lambda r: (list(arms.ALL).index(r["arm"]), r["stage"], r["seed"])):
        e = r["eval"]
        tilt = sum(c["falls"]["tilt"] for c in e["commands"])
        body = sum(c["falls"]["body_on_floor"] for c in e["commands"])
        to_q = f"{r['q']['env_steps'] / 1e6:.1f} M" if r["q"] else "not reached"
        lines.append(f"| {r['arm']} | {r['seed']} | {r['env_steps'] / 1e6:.0f} M | {to_q} | {e['lin_vel_err']}, "
                     f"{e['yaw_rate_err']}; {tilt}, {body} | "
                     f"{sum(reached(c['measured'], c['command'], sum(c['falls'].values()) > 0) for c in e['commands'])}"
                     f" of {len(e['commands'])} | {r['cpu_s'] / 3600:.1f} |")
    lines += ["", "Gait diagrams (final policy, mean action, 0.115 m/s forward, 2 s to 4 s; one character per 20 ms, "
              "# = foot on the ground), seed 0 of each arm:", "", "```"]
    for arm in order:
        r = next((x for x in groups.get((arm, 1), []) if x["seed"] == 0), None)
        if r:
            lines.append(arm)
            lines += [f"  {leg} {c}" for leg, c in r["eval"]["commands"][2].get("contacts", {}).items()]
    lines.append("```")
    return lines


def svg(rows: list[dict], path: Path) -> None:
    """Linear-velocity error against environment steps, one panel per arm (the stage with the most steps), one line
    per seed; the dashed line is Q's bound."""
    best = {}
    for r in rows:
        if r["stage"] >= best.get((r["arm"], r["seed"]), r)["stage"]:
            best[r["arm"], r["seed"]] = r
    order = [a for a in arms.ALL if any(k[0] == a for k in best)]
    w, h, cols, ymax = 230, 130, 4, 0.16
    n_rows = (len(order) + cols - 1) // cols
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{cols * w}" height="{n_rows * h}" '
           f'font-family="sans-serif" font-size="10">', '<rect width="100%" height="100%" fill="white"/>']
    for i, arm in enumerate(order):
        x0, y0 = (i % cols) * w + 30, (i // cols) * h + 15
        pw, ph = w - 40, h - 35
        runs = [r for (a, _), r in best.items() if a == arm]
        xmax = max(r["env_steps"] for r in runs)
        out.append(f'<rect x="{x0}" y="{y0}" width="{pw}" height="{ph}" fill="none" stroke="#999"/>')
        out.append(f'<text x="{x0 + 4}" y="{y0 + 11}">{arm} (to {xmax / 1e6:.0f} M steps; top {ymax} m/s)</text>')
        yq = y0 + ph - ph * arms.Q_BOUNDS["lin_vel_err"] / ymax
        out.append(f'<line x1="{x0}" x2="{x0 + pw}" y1="{yq:.1f}" y2="{yq:.1f}" stroke="#c00" stroke-dasharray="3,3"/>')
        for r in runs:
            pts = " ".join(
                f"{x0 + pw * c['env_steps'] / xmax:.1f},{y0 + ph - ph * min(c['lin_vel_err'], ymax) / ymax:.1f}"
                for c in r["curve"])
            out.append(f'<polyline points="{pts}" fill="none" stroke="#1f5fa8" stroke-width="0.8"/>')
    out.append("</svg>")
    path.write_text("\n".join(out) + "\n", encoding="utf-8")


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("results", type=Path)
    p.add_argument("--markdown", type=Path)
    p.add_argument("--svg", type=Path)
    a = p.parse_args(argv)
    rows = load(a.results)
    lines = report(rows)
    print("\n".join(lines))
    if a.markdown:
        a.markdown.write_text("\n".join(lines) + "\n", encoding="utf-8")
    if a.svg:
        svg(rows, a.svg)
    return 0


if __name__ == "__main__":
    sys.exit(main())
