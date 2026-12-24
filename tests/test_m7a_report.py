"""The M7a report (Issue #199): scripts/m7a_report.py on a small results file.

Pass criteria: runs are grouped by the form and seed in their run.json; a form passes when L1-L3 hold on at least
4 of its seeds, whatever L4 and L5 say; the exit code is 0 only when every form passes.
"""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import m7a_report  # noqa: E402

SUMMARY = {m7a_report.COMMAND: {"torque_p95": [0.5, 0.6], "second_difference": [0.001, 0.002]}}


def policy(walks: bool, l5: bool = False):
    p = {k: walks for k in ("L1", "L2", "L3")}
    p.update({"L4": True, "L5": l5})
    return {"pass": p, "failures": {}, "summary": SUMMARY}


def write_runs(tmp_path, walking: dict) -> Path:
    pol = {"base": policy(True)}
    for form, flags in walking.items():
        for seed, w in enumerate(flags):
            d = tmp_path / f"{form}-{seed}"
            d.mkdir()
            (d / "run.json").write_text(json.dumps({"config": {"form": form, "seed": seed}, "steps_asked": 2_000_000}))
            pol[str(d)] = policy(w)
    path = tmp_path / "results.json"
    path.write_text(json.dumps({"rows": [], "policies": pol}))
    return path


def test_four_of_five_passes_and_three_does_not(tmp_path):
    path = write_runs(tmp_path, {"split": [True, True, True, True, False], "central": [True, True, True, False, False]})
    lines, result = m7a_report.table(json.loads(path.read_text()))
    assert result["split"] == {"seeds": 5, "walking": 4, "pass": True}
    assert result["central"] == {"seeds": 5, "walking": 3, "pass": False}
    assert m7a_report.main([str(path)]) == 1
    assert any("L1–L3 on 4 of 5" in line for line in lines)


def test_l5_failure_does_not_stop_walking(tmp_path):
    path = write_runs(tmp_path, {"split": [True] * 5, "central": [True] * 5})
    md = tmp_path / "t.md"
    assert m7a_report.main([str(path), "--markdown", str(md)]) == 0
    assert "**fail**" in md.read_text()  # L5 is reported as failed
