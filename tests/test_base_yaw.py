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
