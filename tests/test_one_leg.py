"""The one-leg check of M4a (Issue #196): erg/one_leg.py and scripts/one_leg_check.py, without hardware.

Pass criteria:
- the hanging-leg simulation is deterministic, the torso does not move, and the leg follows its targets (every
  joint within 0.2 rad of its target after the first cycle);
- `compare` passes a recording against itself and fails one shifted by 0.1 rad on one joint, and P2 fails on an
  error flag;
- `run` drives a simulated servo (erg.bench.SimServoPort) through the targets, with the firmware's zero and sign,
  and records one row per control period;
- the script's simulate and compare commands work end to end.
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
