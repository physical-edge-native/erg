"""The parts of all four legs (Issue #122): erg.cad_leg.body_parts and is_mirrored.

Pass criteria:
- every leg has every part, each lying on the bed (lowest point at z = 0), with the front-left part's volume;
- the rule of mirroring: the right legs' parts are mirrored, and of the shoulders the front-right's and the
  hind-left's (the hind-right's is the front-left's, turned);
- a mirrored part mirrored back has the front-left part's centre of mass, and for the shoulder and the thigh (not
  symmetric) the mirrored part's centre of mass is on the other side.
"""

import pytest
from build123d import CenterOf, Plane, Pos, mirror

from erg import cad_leg

LEGS = ("FL", "FR", "HL", "HR")


@pytest.fixture(scope="module")
def parts():
    return cad_leg.body_parts()


def test_every_leg_has_every_part_on_the_bed(parts):
    assert set(parts) == {f"{leg}_{name}" for leg in LEGS for name in cad_leg.LEG_PARTS}
    for leg in LEGS:
        for name in cad_leg.LEG_PARTS:
            s = parts[f"{leg}_{name}"]
            assert abs(s.bounding_box().min.Z) < 1e-9
            assert s.volume == pytest.approx(parts[f"FL_{name}"].volume, rel=1e-9)


def test_mirroring_rule():
    assert [cad_leg.is_mirrored(leg, "shoulder") for leg in LEGS] == [False, True, True, False]
    assert [cad_leg.is_mirrored(leg, "thigh") for leg in LEGS] == [False, True, False, True]


def _recentred(s):
    b = s.bounding_box()
    return Pos(-(b.min.X + b.max.X) / 2, -(b.min.Y + b.max.Y) / 2, -b.min.Z) * s


@pytest.mark.parametrize("name", ["shoulder", "thigh"])
def test_mirrored_parts_are_mirror_images(parts, name):
    """Compared by the centre of mass, which a mirror across the bed's XZ plane reflects in y: mirrored back, the
    front-right part has the front-left's centre; the front-right part's own centre is on the other side."""
    fl, fr = parts[f"FL_{name}"], parts[f"FR_{name}"]
    c_fl = fl.center(CenterOf.MASS)
    c_back = _recentred(mirror(fr, Plane.XZ)).center(CenterOf.MASS)
    assert (c_back - c_fl).length < 1e-6
    c_fr = fr.center(CenterOf.MASS)
    assert abs(c_fr.Y - c_fl.Y) > 0.1  # mm: the part is not symmetric, so the right part is not the left one


def test_torso_print_parts():
    """Issue #122: the torso as printed keeps its battery tray (cad_leg.torso, cut for the test cradle, does not), and
    each torso part is one shell above JLC3DP's MJF minimum (2 x 2 x 10 mm, #155), lying on the bed. The torso and
    lid together weigh no more than the model's printed torso (erg/design.py PLA_TORSO; the cradles' cuts make the
    model's figure a little high)."""
    from erg import cad_l1, design
    parts = cad_leg.torso_print_parts()
    assert set(parts) == {"torso", "lid", "battery_spacer", "battery_clip"}
    t = parts["torso"].bounding_box().size
    assert t.Z > 50.0  # floor to deck plus the battery tray under the floor
    for name, s in parts.items():
        assert len(s.solids()) == 1, name
        assert abs(s.bounding_box().min.Z) < 1e-9, name
        small, mid, large = sorted((s.bounding_box().size.X, s.bounding_box().size.Y, s.bounding_box().size.Z))
        assert small >= 2.0 - 1e-6 and mid >= 2.0 and large >= 10.0, name
    assert cad_l1.mass(parts["torso"]) + cad_l1.mass(parts["lid"]) <= design.PLA_TORSO
