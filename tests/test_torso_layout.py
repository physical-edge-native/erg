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
    assert T.fits(T.SWITCH, clear)
    estop = T.ESTOP  # stands higher than the region on its collar (#129); checked on its own
    boxes = [Pos(*clear.centre) * Box(*clear.size), Pos(*estop.centre) * Box(*estop.size)]
    for pose in reached_poses() + poses():
        for name, s in cad_l1.leg_solids(*pose).items():
            for box in boxes:
                o = box & s
                assert o is None or o.volume < 1e-6, (name, np.round(pose, 2))


def test_stop_button_body_clears_the_electronics():
    """#129 (a'): the stop button's body under its collar touches no electronics box and ends above the adapters."""
    body = T.estop_body()
    for it in T.electronics():
        assert not T.overlap(body, it), it.name
    adapters_top = max(it.centre[2] + it.size[2] / 2 for it in T.electronics() if it.name.endswith("_adapter"))
    assert body.centre[2] - body.size[2] / 2 >= adapters_top + 1.0


def test_head_mount_and_passage():
    """Issue #149 (maintainer's decision of 2026-12-03): the head pad sits on the deck ahead of the lid opening, inside
    the torso's outline, clear of every leg part at every pose of the stand-up sequence; its four M3 holes are 30.5 mm
    apart and each takes a nut from the side; the cable passage goes through the deck over the corridor between the
    front abduction servos and opens under the head."""
    pad = T.head_pad()
    x0 = pad.centre[0] - pad.size[0] / 2
    assert x0 >= cad_l1.LID_OPENING_X + cad_l1.LID_OPENING[0] / 2 + 1.0  # ahead of the lid opening
    assert pad.centre[0] + pad.size[0] / 2 <= T.LENGTH / 2  # within the torso's front
    passage = T.head_passage()
    assert passage.size[1] / 2 < 4.9  # inside the corridor between the front abduction servos
    for s in T.abduction_servos():
        assert not T.overlap(passage, s), s.name
    torso = cad_l1.torso()
    z_top = pad.centre[2] + pad.size[2] / 2
    for sx in (1, -1):
        for sy in (1, -1):
            hx, hy = T.HEAD_PAD_X + sx * T.HEAD_HOLES / 2, sy * T.HEAD_HOLES / 2
            assert not torso.is_inside((hx, hy, z_top - 0.5))  # the hole is open from the top
            assert not torso.is_inside((hx, hy + sy * 3.0, pad.centre[2] - pad.size[2] / 2 + 2.3))  # the nut slot
            assert torso.is_inside((hx - sx * 3.5, hy, z_top - 0.3))  # material beside the hole, towards the centre
    assert not torso.is_inside((T.HEAD_PASSAGE_X, 0.0, T.LID_Z + T.T / 2))  # the passage through the deck
    box = Pos(*pad.centre) * Box(*pad.size)
    for pose in reached_poses() + poses():
        for name, s in cad_l1.leg_solids(*pose).items():
            o = box & s
            assert o is None or o.volume < 1e-6, (name, np.round(pose, 2))


def test_converter_under_the_floor():
    """The shared 5 V converter (#126, #151) sits under the floor behind the battery tray, inside the torso's outline,
    no lower than the tray, and clear of every leg part at every pose of the stand-up sequence."""
    c, tray = T.converter(), T.battery_tray()
    assert not T.overlap(c, tray)
    assert c.centre[2] + c.size[2] / 2 <= T.FLOOR_Z - T.T + 1e-9
    assert c.centre[2] - c.size[2] / 2 >= tray.centre[2] - tray.size[2] / 2  # not below the tray's bottom
    assert abs(c.centre[0]) + c.size[0] / 2 <= T.LENGTH / 2 and c.size[1] / 2 <= T.WIDTH / 2
    box = Pos(*c.centre) * Box(*c.size)
    for pose in reached_poses() + poses():
        for name, s in cad_l1.leg_solids(*pose).items():
            o = box & s
            assert o is None or o.volume < 1e-6, (name, np.round(pose, 2))


def test_layout_drawing():
    """The layout drawing (scripts/draw_torso_layout.py) is valid SVG, names every part and has a legend entry for each
    kind, and the checked-in drawing is the one the script makes from the current layout."""
    import sys
    import xml.dom.minidom
    from pathlib import Path
    root = Path(__file__).resolve().parent.parent
    sys.path.insert(0, str(root / "scripts"))
    import draw_torso_layout as D
    svg = D.draw()
    xml.dom.minidom.parseString(svg)
    for text in ("stop button", "5 V converter", "battery tray", "head pad", "power switch"):
        assert text in svg
    saved = (root / "docs/design/images/torso-layout.svg").read_text(encoding="utf-8").replace("\r\n", "\n")
    assert svg == saved


def test_converter_is_a_collision_box_in_the_model():
    """#167: the 5 V converter's holder is in the MuJoCo model as a collision box, at the layout's place (within 1 mm,
    with its 1 mm wall)."""
    from erg import robot
    m = robot.load()
    g = m.geom("converter")
    c = T.converter()
    assert np.allclose(np.array(g.pos) * 1000 - np.array([0, 0, 0]), [c.centre[0], 0.0, c.centre[2]], atol=1.0)
    assert all(abs(2000 * g.size[i] - c.size[i]) <= 2.1 for i in range(3))
