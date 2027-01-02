"""The base controller's optional integral on the gyroscope's yaw rate (Issue #264)."""
import numpy as np

from erg import base_controller as bc
from erg.servo import ServoParams

KW = dict(seed=900001, seconds=10.0, window=4.0, servo=ServoParams(), randomize_servo=True)


def test_off_by_default_and_bit_identical():
    assert bc.LegController("FL").yaw_integral == 0.0
    a = bc.run((0.1, 0.0, 0.0), **{**KW, "seconds": 2.0, "window": 1.0})
    b = bc.run((0.1, 0.0, 0.0), yaw_integral=0.0, yaw_gain=bc.YAW_GAIN, setup=lambda e: None,
               **{**KW, "seconds": 2.0, "window": 1.0})
    assert np.array_equal(a.targets, b.targets)


def test_integral_reduces_the_turning_error():
    for command in ((0.1, 0.0, 0.0), (0.1, 0.0, -0.3)):
        off = bc.run(command, **KW)
        on = bc.run(command, yaw_integral=0.5, **KW)
        assert not on.fell
        assert abs(on.yaw_rate - command[2]) < 0.5 * abs(off.yaw_rate - command[2])
        assert abs(on.yaw_rate - command[2]) < 0.02


def test_integral_is_bounded():
    c = bc.LegController("FL", yaw_integral=100.0)
    e = bc.env_mod.Env()
    obs = e.reset(0, (0.0, 0.0, 0.3))
    for _ in range(50):
        c.step(bc.leg_input(obs[0], "FL"))
    assert abs(c.yaw_int) <= bc.YAW_INTEGRAL_LIMIT


def test_hold_rules_of_the_integral():
    """The reference records cover every rule: kept while standing and while the gyroscope is invalid, updated
    otherwise, and the same on a second run."""
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
    import yaw_vectors as yv

    rec = yv.records()
    assert rec == yv.records()
    for leg in rec:
        ints = [r["yaw_int"] for r in leg]
        # standing: kept (in the period in which the leg starts to hold it still ran its step once)
        held = [k for k, r in enumerate(leg) if r["hold"] and leg[k - 1]["hold"]]
        assert len(held) > 20 and all(ints[k] == ints[k - 1] for k in held)
        assert all(ints[k] == ints[yv.INVALID[0] - 1] for k in range(*yv.INVALID))  # invalid gyroscope: kept
        moving = [k for k, r in enumerate(leg) if not r["hold"] and r["gyro_valid"] and k > 0]
        assert sum(ints[k] != ints[k - 1] for k in moving) > 0.9 * len(moving)
        assert ints[yv.STOP[1] + 5] != 0.0 and abs(max(ints, key=abs)) <= bc.YAW_INTEGRAL_LIMIT
    plain = yv.records(yaw_integral=0.0)
    assert all(r["yaw_int"] == 0.0 for leg in plain for r in leg)
