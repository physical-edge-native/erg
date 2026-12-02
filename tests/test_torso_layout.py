"""The closed torso's layout (Issue #136; docs/design/2026-12-02-torso-layout.md).

Pass criteria, as stated in the record:
- every electronics box lies inside the torso's interior and touches neither the abduction servos nor another box;
- the battery tray, under the floor, takes the largest pack the record accepts and the pack the parts list names
  (G-FORCE 3S 1300 mAh, 86 x 30 x 17 mm);
- the stop button and the power switch on the lid lie inside the region the thighs never reach in the righting
  sequence, and that region is clear of every leg part at every pose the stand-up sequence reaches in MuJoCo.
"""

from itertools import combinations

import numpy as np
from build123d import Box, Pos

from erg import cad_l1, torso_layout as T
from test_cad_l1 import poses, reached_poses


def test_electronics_fit_inside_without_touching():
    inside = T.interior()
    items = T.electronics()
    for it in items:
        assert T.fits(it, inside), it.name
        for s in T.abduction_servos():
            assert not T.overlap(it, s), (it.name, s.name)
    for a, b in combinations(items, 2):
        assert not T.overlap(a, b), (a.name, b.name)


def test_battery_tray_takes_the_stated_packs():
    w, l, h = T.TRAY_INNER
    for pack in (T.BATTERY_MAX, (30.0, 86.0, 17.0)):  # the largest accepted; G-FORCE 3S 1300 mAh
        assert pack[0] + 2.0 <= w and pack[1] + 2.0 <= l and pack[2] + 2.0 <= h, pack
    tray = T.battery_tray()
    assert tray.centre[2] + tray.size[2] / 2 <= T.FLOOR_Z - T.T + 1e-9  # under the floor
    assert tray.size[1] <= T.WIDTH  # within the body's width, the mouth on one side


def test_lid_items_stay_out_of_the_righting_path():
    clear = T.lid_clear()
    for it in (T.ESTOP, T.SWITCH):
        assert T.fits(it, clear), it.name
    box = Pos(*clear.centre) * Box(*clear.size)
    for pose in reached_poses() + poses():
        for name, s in cad_l1.leg_solids(*pose).items():
            o = box & s
            assert o is None or o.volume < 1e-6, (name, np.round(pose, 2))
