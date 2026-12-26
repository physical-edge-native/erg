"""Training randomisation ranges from the bench fits (Issue #221; the rule decided on PR #212).

Pass criteria, on made-up fit files:
- each spread equals max(whole range over the servos, |other half - main|) / |main|, worked out by hand below;
- kp's spread is raised to 0.2 when the rule gives less; a spread of 1 or more is capped at 0.9;
- a parameter fitted as 0 gets no spread; fewer than two servo fits are refused;
- `servo_bench.py spreads` writes a file that erg.servo.ServoParams.from_file loads, with the inputs' hashes.

Written with an AI assistant.
"""

import json
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from erg import bench, servo

ROOT = Path(__file__).resolve().parent.parent


def _fit(**changes) -> dict:
    return {"params": replace(servo.ServoParams(), kd=0.0, **changes).to_dict(), "cost": 1.0}


MAIN = _fit(kp=12.0, friction=0.08, armature=0.025, stall_torque=2.8, no_load_speed=5.0)
OTHER = _fit(kp=12.6, friction=0.084, armature=0.026, stall_torque=2.7, no_load_speed=5.0)
SERVOS = [MAIN, _fit(kp=12.3, friction=0.07, armature=0.024, stall_torque=3.0, no_load_speed=5.5),
          _fit(kp=11.9, friction=0.12, armature=0.025, stall_torque=2.9, no_load_speed=4.8)]


def test_spreads_follow_the_rule():
    out = bench.spreads_from_fits(MAIN, OTHER, SERVOS)
    s = out["spreads"]
    # kp: servos 11.9..12.3 -> 0.4; halves 0.6 -> 0.6 / 12 = 0.05, raised to the floor 0.2
    assert s["kp"] == 0.2
    # friction: servos 0.07..0.12 -> 0.05; halves 0.004 -> 0.05 / 0.08 = 0.625
    assert s["friction"] == pytest.approx(0.625)
    # armature: servos 0.024..0.025 -> 0.001; halves 0.001 -> 0.04
    assert s["armature"] == pytest.approx(0.04)
    # stall torque: servos 2.8..3.0 -> 0.2; halves 0.1 -> 0.2 / 2.8
    assert s["stall_torque"] == pytest.approx(0.2 / 2.8)
    # no-load speed: servos 4.8..5.5 -> 0.7; halves 0 -> 0.14
    assert s["no_load_speed"] == pytest.approx(0.14)
    assert "kd" not in s and "fitted as 0" in out["derivation"]["parameters"]["kd"]["note"]


def test_cap_and_refusal():
    wide = [MAIN, _fit(kp=12.0, friction=0.2)]
    assert bench.spreads_from_fits(MAIN, MAIN, wide)["spreads"]["friction"] == bench.SPREAD_CAP
    with pytest.raises(ValueError):
        bench.spreads_from_fits(MAIN, OTHER, [MAIN])


def test_script_writes_a_servo_model_file(tmp_path):
    paths = {}
    for name, fit in (("main", MAIN), ("other", OTHER), ("s2", SERVOS[1]), ("s3", SERVOS[2])):
        paths[name] = tmp_path / f"{name}.json"
        paths[name].write_text(json.dumps(fit), encoding="utf-8")
    out = tmp_path / "servo-model.json"
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "servo_bench.py"), "spreads", "--main",
                        str(paths["main"]), "--other-half", str(paths["other"]), "--servos", str(paths["main"]),
                        str(paths["s2"]), str(paths["s3"]), "--out", str(out)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    p = servo.ServoParams.from_file(out)
    assert p.kp == 12.0 and dict(p.spreads)["kp"] == 0.2
    data = json.loads(out.read_text(encoding="utf-8"))
    assert data["inputs"]["main"]["sha256"] == bench.sha256(paths["main"]) and len(data["inputs"]["servos"]) == 3
