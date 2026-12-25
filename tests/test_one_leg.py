"""The one-leg check of M4a (Issue #196): erg/one_leg.py and scripts/one_leg_check.py, without hardware.

Pass criteria:
- the hanging-leg simulation is deterministic, the torso does not move, and the leg follows its targets (every
  joint within 0.2 rad of its target after the first cycle);
- `compare` passes a recording against itself and fails one shifted by 0.1 rad on one joint, and P2 fails on an
  error flag;
- `run` drives a simulated servo (erg.bench.SimServoPort) through the targets, with the firmware's zero and sign,
  and records one row per control period;
- the script's simulate and compare commands work end to end;
- `plot` (#209) writes an SVG that parses, with three joint panels, each with its target, measured and simulated
  lines and its RMS, and a title naming the servo model.
"""

import math
import sys
from pathlib import Path

import numpy as np

from erg import bench, gait, one_leg, robot
from erg.servo import ServoParams

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import one_leg_check  # noqa: E402


def test_simulation_is_deterministic_and_follows_the_targets():
    a = one_leg.simulate(cycles=2, params=ServoParams())
    b = one_leg.simulate(cycles=2, params=ServoParams())
    assert np.array_equal(a.view(np.uint64), b.view(np.uint64))
    assert a.shape == (round(2 * gait.PERIOD / robot.CONTROL_PERIOD), len(one_leg.COLUMNS))
    after = a[a[:, 0] >= gait.PERIOD]
    assert np.max(np.abs(after[:, 4:7] - after[:, 1:4])) < 0.2


def test_compare():
    s = one_leg.simulate(cycles=1)
    assert one_leg.compare(s, s).p1
    shifted = s.copy()
    shifted[:, 6] += 0.1
    res = one_leg.compare(shifted, s)
    assert not res.p1 and math.isclose(res.rms[2], 0.1, rel_tol=1e-9)
    errors = np.zeros((len(s), 3))
    errors[5, 1] = 0x20
    assert not one_leg.compare(s, s, errors).p2


def test_run_on_a_simulated_servo():
    port = bench.SimServoPort(ServoParams(), servo_id=7)
    joints = [one_leg.Joint(7, zero=2048, sign=-1)]
    rows = one_leg.run(port, joints, cycles=1, ramp=0.5, log=lambda *_: None, axes=(1,))  # the hip flexion joint
    assert rows.shape == (round(gait.PERIOD / robot.CONTROL_PERIOD), len(one_leg.RUN_COLUMNS))
    assert np.all(np.isnan(rows[:, [1, 3, 4, 6]]))  # only the hip flexion joint was driven
    assert np.min(rows[:, 2]) > 0.7  # its targets
    assert np.all(np.abs(rows[:, 5] - rows[:, 2]) < 0.2)
    assert port.regs[0x28] == 0  # torque off at the end


def test_script_end_to_end(tmp_path):
    sim = tmp_path / "sim.csv"
    assert one_leg_check.main(["simulate", "--cycles", "1", "--out", str(sim)]) == 0
    assert one_leg_check.main(["compare", str(sim), str(sim)]) == 0


def test_plot(tmp_path):
    import xml.etree.ElementTree as ET

    sim = tmp_path / "sim.csv"
    meas = tmp_path / "meas.csv"
    out = tmp_path / "leg.svg"
    assert one_leg_check.main(["simulate", "--cycles", "1", "--out", str(sim)]) == 0
    rows, cols = one_leg_check.load(str(sim))
    rows[:, 5] += 0.02
    one_leg_check.save(str(meas), rows, cols)
    assert one_leg_check.main(["plot", str(meas), str(sim), "--out", str(out), "--servo-model", "assumed"]) == 0
    root = ET.parse(out).getroot()
    ns = "{http://www.w3.org/2000/svg}"
    panels = [g for g in root.iter(ns + "g") if g.get("class") == "panel"]
    assert len(panels) == 3
    for g in panels:
        assert {p.get("class") for p in g.iter(ns + "polyline")} == {"target", "measured", "simulated"}
    texts = " ".join(t.text or "" for t in root.iter(ns + "text"))
    assert "assumed servo model" in texts and "RMS 0.020 rad" in texts and texts.count("RMS 0.000 rad") == 2
