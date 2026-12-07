"""The stop logic between the legs (Issue #128, step 6 (a) and (b); docs/design/2026-12-02-safety-states.md).

Pass criteria, as stated in the design record:
- a stop seen by one leg reaches all four within 60 ms (3 control periods) on the ring of neighbours, with a link delay
  of a few milliseconds;
- the operator's "alive" message missing: every leg damps after 0.3 s (15 periods), not before;
- the links between legs down: every leg damps after 0.1 s (5 periods);
- the body button: damps after 2 periods open, not after a single bounce;
- the battery below 10.5 V for 0.2 s (10 periods) damps every leg; a shorter dip does not (#171);
- an invalid (NaN) neighbour message damps its receiver;
- 2 % random message loss for 20 s does not stop the robot;
- damping is left only by a reset with every input healthy.
"""

import numpy as np

from erg import stop_logic as S
from erg.links import Network


def first_damping(states):
    """For each leg, the first period it is damping (None if never)."""
    return [next((k for k, s in enumerate(states) if s[leg]), None) for leg in range(4)]


def test_stop_reaches_all_legs_within_60_ms():
    net = Network("neighbours", lat_us=3000, jitter_us=1000, seed=1)
    states = S.spread(net, 40, inputs=lambda k, leg: S.Received(operator_stop=(leg == 2 and k >= 10)))
    first = first_damping(states)
    assert first[2] == 10
    assert max(first) - 10 <= 3, first


def test_alive_timeout():
    net = Network("neighbours", lat_us=3000, seed=2)
    states = S.spread(net, 60, inputs=lambda k, leg: S.Received(alive=k < 20))
    # alive last arrives in period 19; 15 periods without it: damping in period 34
    assert first_damping(states) == [34, 34, 34, 34]


def test_links_down_damps_every_leg_in_100_ms():
    net = Network("neighbours", loss=1.0, seed=3)
    assert first_damping(S.spread(net, 20)) == [4, 4, 4, 4]


def test_button_needs_two_periods():
    net = Network("neighbours", lat_us=3000, seed=4)
    bounce = S.spread(net, 30, inputs=lambda k, leg: S.Received(button_open=(k == 10)))
    assert first_damping(bounce) == [None] * 4
    held = S.spread(net, 30, inputs=lambda k, leg: S.Received(button_open=(k >= 10)))
    assert first_damping(held) == [11] * 4  # the loop reaches all four boards directly


def test_low_voltage_needs_two_tenths_of_a_second():
    net = Network("neighbours", lat_us=3000, seed=7)
    dip = S.spread(net, 40, inputs=lambda k, leg: S.Received(voltage=10.0 if 10 <= k < 19 else 11.4))
    assert first_damping(dip) == [None] * 4  # 9 periods (0.18 s) below the limit
    low = S.spread(net, 40, inputs=lambda k, leg: S.Received(voltage=10.4 if k >= 10 else 11.4))
    assert first_damping(low) == [19] * 4  # every leg reads its own servos
    edge = S.spread(net, 40, inputs=lambda k, leg: S.Received(voltage=S.LOW_VOLTAGE))
    assert first_damping(edge) == [None] * 4


def test_invalid_message_damps_the_receiver():
    net = Network("neighbours", lat_us=3000, seed=5)
    bad = lambda k, leg: np.full(13, np.nan) if (leg == 0 and k == 10) else np.zeros(13)  # noqa: E731
    first = first_damping(S.spread(net, 30, values=bad))
    receivers = [d for d in range(4) if d in net.targets(0)]
    assert all(first[d] == 11 for d in receivers), (first, receivers)
    assert first[0] is not None and first[0] <= 13  # leg 0 learns it from its neighbours' flags


def test_random_loss_does_not_stop_the_robot():
    net = Network("neighbours", loss=0.02, lat_us=3000, jitter_us=1000, seed=6)
    assert first_damping(S.spread(net, 1000)) == [None] * 4  # 20 s


def test_reset_needs_healthy_inputs():
    leg = S.LegStop(neighbours=(1, 3))
    leg.step(S.Received(operator_stop=True, neighbours={1: (False, np.zeros(13)), 3: (False, np.zeros(13))}))
    assert leg.damping and leg.reason == "operator"
    assert not leg.reset(S.Received(button_open=True, neighbours={1: (False, np.zeros(13)), 3: (False, np.zeros(13))}))
    assert not leg.reset(S.Received(neighbours={1: (True, np.zeros(13)), 3: (False, np.zeros(13))}))
    assert not leg.reset(S.Received(voltage=10.0, neighbours={1: (False, np.zeros(13)), 3: (False, np.zeros(13))}))
    assert leg.reset(S.Received(neighbours={1: (False, np.zeros(13)), 3: (False, np.zeros(13))}))
    assert not leg.damping
