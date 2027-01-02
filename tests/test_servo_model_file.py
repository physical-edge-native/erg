"""Servo model files for training and evaluation (Issue #219): erg.servo.ServoParams.from_file, its spreads, and
their use in scripts/train.py, erg.ppo and scripts/evaluate_learning.py.

Pass criteria:
- a file in the form `scripts/servo_bench.py fit --out` writes (params plus other keys) loads, and to_dict/from_dict
  round-trip; unknown parameters and spreads outside SPREAD_PARAMETERS or [0, 1) are refused;
- a file with the default values gives the same observations, bit for bit, as ServoParams() through erg.ppo's
  environment (so runs without a file are unchanged, and the file path adds nothing);
- a file's values reach the simulated servo (torque limit, damping, friction, armature);
- with spreads, each named parameter is drawn within its range and the rest keep their values; the draws are
  deterministic for a seed and differ between seeds;
- evaluate_learning.py refuses a run trained with other servo parameters than --servo-params gives.

Written with an AI assistant.
"""

import json
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np
import pytest

from erg import gait, ppo, robot, servo
from erg.env import Env

ROOT = Path(__file__).resolve().parent.parent


def _write(path, params: servo.ServoParams, spreads=None, extra=True):
    data = {"params": params.to_dict()}
    if spreads is not None:
        data["spreads"] = spreads
    if extra:
        data.update({"cost": 1.0, "rms_position": 0.001, "logs": [{"path": "a.csv", "sha256": "0" * 64}]})
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def test_file_round_trip_and_refusals(tmp_path):
    p = replace(servo.ServoParams(), kp=11.0, delay=0.012, target_rate=4.0)
    assert servo.ServoParams.from_file(_write(tmp_path / "a.json", p)) == p
    q = servo.ServoParams.from_file(_write(tmp_path / "b.json", p, {"kp": 0.2, "armature": 0.1}))
    assert q.spreads == (("armature", 0.1), ("kp", 0.2))
    assert servo.ServoParams.from_dict(q.to_dict()) == q
    with pytest.raises(ValueError):
        servo.ServoParams.from_dict({**p.to_dict(), "unknown": 1.0})
    with pytest.raises(ValueError):
        servo.ServoParams.from_dict({**p.to_dict(), "spreads": {"delay": 0.1}})
    with pytest.raises(ValueError):
        servo.ServoParams.from_dict({**p.to_dict(), "spreads": {"kp": 1.0}})


def _observations(servo_params, seed=3, steps=20):
    cfg = ppo.Config(form="central", servo="random", servo_params=servo_params)
    env = Env(central=True, servo=ppo.servo_params(cfg.servo, cfg.servo_params), randomize_servo=True)
    obs = [env.reset(seed, (0.2, 0.0, 0.0))]
    for k in range(steps):
        obs.append(env.step(gait.trot_targets(k * robot.CONTROL_PERIOD, 0.2)))
    return env.servo.p, np.array(obs)


def test_default_values_from_a_file_change_nothing(tmp_path):
    from_file = servo.ServoParams.from_file(_write(tmp_path / "d.json", servo.ServoParams())).to_dict()
    pa, a = _observations(None)
    pb, b = _observations(from_file)
    assert pa == pb and np.array_equal(a, b)


def test_values_reach_the_servo():
    p = replace(servo.ServoParams(), stall_torque=2.5, no_load_speed=4.0, friction=0.09, armature=0.03)
    m, sv = servo.load(servo.ServoParams.from_dict(p.to_dict()))
    d = mujoco.MjData(m)
    robot.reset_standing(m, d)
    sv.reset(d, robot.STAND)
    assert np.all(m.actuator_forcerange == [-2.5, 2.5])
    assert np.allclose(m.dof_damping[sv.dadr], 2.5 / 4.0)
    assert np.all(m.dof_frictionloss[sv.dadr] == 0.09) and np.all(m.dof_armature[sv.dadr] == 0.03)


def test_spreads_draw_within_their_ranges():
    spreads = {"kp": 0.2, "stall_torque": 0.1, "armature": 0.3}
    base = servo.ServoParams.from_dict({**servo.ServoParams().to_dict(), "spreads": spreads})
    m, sv = servo.load(base)
    d = mujoco.MjData(m)
    robot.reset_standing(m, d)
    drawn = []
    for seed in (1, 1, 2, 3, 4, 5):
        sv.reset(d, robot.STAND, np.random.Generator(np.random.PCG64([seed, 70])))
        drawn.append(sv.p)
    assert drawn[0] == drawn[1] and drawn[0] != drawn[2]
    for p in drawn:
        for k, s in spreads.items():
            assert (1 - s) * getattr(base, k) <= getattr(p, k) <= (1 + s) * getattr(base, k)
        assert p.kd == base.kd and p.friction == base.friction and p.no_load_speed == base.no_load_speed
        assert base.delay_range[0] <= p.delay <= base.delay_range[1]
    assert m.actuator_forcerange[0, 1] == drawn[-1].stall_torque


def test_evaluation_refuses_a_mismatched_run(tmp_path):
    run = tmp_path / "run"
    run.mkdir()
    (run / "run.json").write_text(json.dumps({"config": {"servo_params": None}}), encoding="utf-8")
    f = _write(tmp_path / "s.json", replace(servo.ServoParams(), kp=11.0))
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "evaluate_learning.py"), str(run), "--out",
                        str(tmp_path / "out.json"), "--servo-params", str(f)], capture_output=True, text=True)
    assert r.returncode != 0 and "other servo parameters" in r.stderr
