"""Print-ready parts of one leg of body L1 (Issue #72).

Pass criteria:
- every printed part is a valid solid;
- the printed masses of the leg are those used by erg/design.py (and so by the MuJoCo model), to 1 g: shoulder,
  thigh with its spacer, crank with the carbon tube (4 x 3 mm, density 1.55 g/cm^3), shank with foot. The torso with
  detailed cradles is lighter than the design's torso (the layout's side walls reached into the abduction servos and
  their horns, which the detailed torso opens); it is checked not to be heavier, and the design keeps the layout's
  value until the whole torso is detailed;
- at the knee servo's stall torque the push rod's force stays under the tube's Euler buckling load divided by a safety
  factor of 2 at standing and over the stand-up sequence (docs/design/2026-11-27-leg-print.md);
- every screw hole is where the servo's (or horn's, or crank's) pattern parameters put it: no material on the hole's
  axis, material just outside the hole's radius;
- no two parts overlap (overlap volume under 0.5 mm^3, as in tests/test_cad_l1.py) at the standing posture, over the
  hand-made trot, at the hip flexion limits and at the knee limits; parts screwed or pinned to each other are not
  checked against each other;
- during the stand-up sequence the limits of tests/test_cad_l1.py hold (150 mm^3 for the pairs that touch while the
  body rolls, 0.5 mm^3 for all others);
- the export writes a non-empty STEP and STL file per part, each part lying on the bed (z = 0) in its print
  orientation.
"""

from itertools import combinations

from math import pi

import numpy as np
import pytest
from build123d import Location, Plane, Pos, Rot

from erg import cad_l1, cad_leg, design, knee_limit
from test_cad_l1 import TOUCHING, poses, reached_poses

PAIRS_IN_CONTACT = {  # parts screwed or pinned to each other
    frozenset(p) for p in [("torso", "abd_servo"), ("abd_servo", "shoulder"), ("shoulder", "hip_servo"),
                           ("hip_servo", "thigh"), ("thigh", "knee_servo"), ("knee_servo", "crank"),
                           ("crank", "rod"), ("rod", "shank"), ("thigh", "shank"), ("shank", "foot"),
                           ("foot", "switch"), ("foot", "foot_pin"), ("switch", "foot_pin")]
    # the pin's fit in the foot and under the switch is checked in test_foot_holds_the_d2gw_switch
}


@pytest.fixture(scope="module")
def parts():
    return cad_leg.print_parts()


def test_parts_are_valid(parts):
    for name, s in parts.items():
        assert s.is_valid, name


def test_masses_match_the_design(parts):
    m = {name: cad_leg.mass(s) for name, s in parts.items()}
    expected = {
        "shoulder": (m["shoulder"], design.SHOULDER),
        "thigh": (m["thigh"], design.THIGH_LINK),  # with its spacer since #155
        "crank and rod": (m["crank"] + cad_leg.rod_mass(), design.PUSH_ROD),
        "shank and foot": (m["shank"] + m["foot"] + m["foot_pin"], design.SHANK_LINK),
    }
    for name, (got, want) in expected.items():
        assert abs(got - want) < 0.001, (name, got)
    assert cad_leg.mass(cad_leg.torso()) <= design.PLA_TORSO


def assert_hole(solid, loc: Location, x: float, y: float, z: float, d: float, axis: str = "z"):
    """In the frame `loc`: no material at (x, y, z) on the hole's axis, material at 0.5 mm outside its radius."""
    side = {"z": (1, 0, 0), "y": (1, 0, 0), "x": (0, 1, 0)}[axis]
    r = d / 2 + 0.5
    on_axis = (loc * Pos(x, y, z)).position
    assert not solid.is_inside(on_axis), (x, y, z)
    for s in (1, -1):
        beside = (loc * Pos(x + s * r * side[0], y + s * r * side[1], z + s * r * side[2])).position
        assert solid.is_inside(beside), (x, y, z, s)


def cap_holes(solid, loc: Location):
    mid = cad_leg.SERVO_FACE + 0.4 + 1.0  # inside the cap's plates
    for x, y in cad_leg.TOP_FRAME_HOLES:
        assert_hole(solid, loc, x, y, mid, cad_leg.M2_HOLE)
    for x, y in cad_leg.BOTTOM_FRAME_HOLES:
        assert_hole(solid, loc, x, y, -mid, cad_leg.M2_HOLE)


def horn_holes(solid, horn: Location, depth: float):
    o = cad_leg.HORN_HOLE_OFFSET
    for dx in (-o, o):
        for dy in (-o, o):
            assert_hole(solid, horn, dx, dy, depth, cad_leg.HORN_SCREW_HOLE)
    assert not solid.is_inside((horn * Pos(0, 0, depth)).position)


def test_screw_holes_follow_the_servo_patterns(parts):
    cap_holes(parts["torso_cradle_fl"], cad_l1.abd_servo_loc())
    cap_holes(parts["shoulder"], cad_l1.hip_servo_loc())
    cap_holes(parts["thigh"], cad_l1.knee_servo_loc())
    abd_horn = Location(Plane(origin=(cad_l1.X_FACE, cad_l1.HIP_Y, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))
    horn_holes(parts["shoulder"], abd_horn, 2.0)
    hip_horn = Location(Plane(origin=(0, cad_leg.TH_HORN_Y, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
    horn_holes(parts["thigh"], hip_horn, 2.5)
    horn_holes(parts["thigh"], hip_horn, 0.5)  # through the spacer, part of the thigh since #155
    knee_horn = Location(Plane(origin=(0, cad_leg.CRANK_Y0, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
    horn_holes(parts["crank"], knee_horn, 1.5)
    # balls at radius CRANK on both cranks
    assert_hole(parts["crank"], Location(), 0, cad_leg.CRANK_FACE_Y - 2.5, cad_leg.CRANK, cad_leg.M2_HOLE, "y")
    crank_tip = Rot(0, np.degrees(cad_leg.CRANK_PHASE), 0)
    assert_hole(parts["shank"], crank_tip, 0, cad_leg.SHANK_Y1 - 2.5, cad_leg.CRANK, cad_leg.M2_HOLE, "y")
    # knee: the M4 screw's hole through the thigh's hub, the bearings' seats in the shank
    assert_hole(parts["thigh"], Location(), 0, cad_leg.THIGH_HUB_Y0 + 2, cad_leg.KNEE_Z, cad_leg.M4_HOLE, "y")
    assert_hole(parts["shank"], Location(), 0, cad_leg.SHANK_Y0 + 1, 0, cad_leg.BEARING_D, "y")


def overlaps(pose, limit=lambda a, b: 0.5):
    solids = {**cad_leg.body_solids(), **cad_leg.leg_solids(*pose)}
    return [(a, b, round((solids[a] & solids[b]).volume, 1)) for a, b in combinations(solids, 2)
            if frozenset((a, b)) not in PAIRS_IN_CONTACT and (solids[a] & solids[b]).volume > limit(a, b)]


KNEE_LIMITS = [(0.0, 0.85, k) for k in design.KNEE_RANGE]


@pytest.mark.parametrize("pose", poses() + KNEE_LIMITS)
def test_no_parts_overlap(pose):
    assert overlaps(pose) == []


def test_stand_up_sequence_fits_the_parts():
    limit = lambda a, b: 150.0 if frozenset((a, b)) in TOUCHING else 0.5  # noqa: E731
    for pose in sorted({tuple(np.round(p, 3)) for p in reached_poses()}):
        assert overlaps(pose, limit) == [], pose


def test_export_writes_every_part(tmp_path):
    out = cad_leg.export(tmp_path)
    assert set(out) == set(cad_leg.PRINT_ORIENTATION)
    for name, (step, stl, _) in out.items():
        assert step.stat().st_size > 1000 and stl.stat().st_size > 1000, name
    for name, solid in cad_leg.print_parts().items():
        assert abs(cad_leg.oriented(name, solid).bounding_box().min.Z) < 1e-6, name


def test_rod_holds_the_stall_torque_where_the_robot_works():
    """At the knee servo's stall torque the rod's force stays under its allowable load (the rod ends' rating) at
    standing and at every knee angle the stand-up sequence reaches; only the knee angles from about -0.42 rad to the
    knee limit at -0.2 rad exceed it, where the firmware lowers the knee torque (erg/knee_limit.py)."""
    allowable = knee_limit.ALLOWABLE
    knees = [p[2] for p in reached_poses()] + [p[2] for p in poses()]
    assert max(cad_leg.rod_force(k) for k in knees) < allowable
    assert cad_leg.rod_force(-0.44) < allowable < cad_leg.rod_force(-0.41)


def test_foot_holds_the_d2gw_switch():
    """The D2GW-SC1L3M foot (Issue #126): the switch fits its pocket without touching the foot, the pocket's lower
    corners keep 2 mm of wall inside the sphere, the leads' straight run ends below the pocket's top (under the
    socket), and the screw through the switch's ear has material around it."""
    foot = cad_leg.foot()
    overlap = foot & cad_leg.switch_body()
    assert overlap is None or overlap.volume < 1e-6
    c = cad_leg.SWITCH_CLEARANCE
    half_diag = ((cad_leg.SWITCH_LENGTH / 2 + c) ** 2 + (cad_leg.SWITCH_THICKNESS / 2 + c) ** 2) ** 0.5
    dz = cad_leg.SWITCH_FACE_BELOW + c
    assert (cad_leg.FOOT_R**2 - dz**2) ** 0.5 - half_diag >= cad_leg.MIN_WALL - 0.05
    lead_end = cad_leg.switch_face() + cad_leg.SWITCH_HEIGHT + cad_leg.LEAD_STRAIGHT
    pocket_top = cad_leg.foot_top() - cad_leg.FOOT_SOCKET_DEPTH - cad_leg.LEAD_FLOOR
    assert lead_end <= pocket_top
    # the pusher pin (Issue #126): unloaded it hangs on its ledge (its head is wider than the bore, so it cannot fall
    # out with the cap off) below the lever's highest free position; pressed flush with the sole, it puts the lever
    # past the latest operating position, short of the total travel position, within the overtravel
    pin = cad_leg.foot_pin()
    for shift in (0.0, cad_leg.PIN_TRAVEL):
        moved = Pos(0, 0, shift) * pin
        for other in (foot, cad_leg.switch_body()):
            o = moved & other
            assert o is None or o.volume < 1e-6, shift
    head_top, ledge, bottom = cad_leg.pin_rest()
    assert min(cad_leg.PIN_HEAD[:2]) > cad_leg.PIN_D + cad_leg.PIN_CLEARANCE
    assert ledge - (-cad_leg.L.SHANK - cad_leg.FOOT_R) >= cad_leg.PIN_GUIDE - 1e-9  # the bore's guide length
    pressed = cad_leg.pressed_lever_reach()
    ttp = 3.6 - 3.0  # catalog TTP from the reference line 3 mm below the face
    op_early = cad_leg.LEVER_OPERATE_REACH + 0.8
    assert pressed <= cad_leg.LEVER_OPERATE_LATE - 0.5  # operates with 0.5 mm to spare at the latest OP
    assert pressed >= ttp + 1.0  # stays 1 mm short of the total travel position
    assert op_early - pressed <= 4.45  # within the catalog's overtravel from the earliest OP
    ex, ez = cad_leg.SWITCH_EAR_HOLE
    assert_hole(foot, Location(), ex, -cad_leg.SWITCH_THICKNESS / 2 - 1.0, cad_leg.switch_face() + ez, cad_leg.M3_HOLE,
                axis="y")


def test_knee_bearings_seat_on_crush_ribs():
    """The knee of Issue #126 (two F684 per knee): in the shank's hub, the bearing's outer diameter is free between
    the ribs and the ribs reach CRUSH_INTERFERENCE inside it; the hub's wall around the bore is at least MIN_WALL; the
    flanges and the shims fit between the thigh's hub and the shank; the test piece has its three rib heights."""
    from math import cos, sin
    shank = cad_leg.shank()
    r = cad_leg.BEARING_D / 2
    y = (cad_leg.SHANK_Y0 + cad_leg.SHANK_Y1) / 2 + 1.0
    a = pi / cad_leg.CRUSH_RIBS  # half-way between two ribs
    assert not shank.is_inside((r * cos(a), y, r * sin(a)))
    rib = r - cad_leg.CRUSH_INTERFERENCE + 0.05
    assert shank.is_inside((rib, y, 0.0))
    assert cad_leg.KNEE_HUB_R - (r + cad_leg.CRUSH_RELIEF) >= cad_leg.MIN_WALL
    # inner bearing's flange, then the shim, then the thigh's hub
    hub_end = cad_leg.SHANK_Y0 - cad_leg.BEARING_FLANGE_T - cad_leg.SHIM_T
    assert cad_leg.thigh().is_inside((0.0, hub_end - 0.2, cad_leg.KNEE_Z + 6.0))
    assert not cad_leg.thigh().is_inside((0.0, hub_end + 0.2, cad_leg.KNEE_Z + 6.0))
    # the two bearings' bodies fill the hub exactly
    assert abs((cad_leg.SHANK_Y1 - cad_leg.SHANK_Y0) - 2 * (cad_leg.BEARING_B - cad_leg.BEARING_FLANGE_T)) < 1e-9
    coupon = cad_leg.knee_coupon()
    assert coupon.is_valid and len(cad_leg.COUPON_INTERFERENCES) == 3
    # the pusher pin's three bores (Issue #126): open on their axis, material just outside the largest
    h = cad_leg.BEARING_D + 6.0
    pitch = cad_leg.BEARING_D + 6.0
    for i, clearance in enumerate(cad_leg.COUPON_PIN_CLEARANCES):
        x = (i - 1) * pitch
        r = (cad_leg.COUPON_PIN_D + clearance) / 2
        assert not coupon.is_inside((x, y, -h / 2 - 2.0))
        assert coupon.is_inside((x + r + 0.3, y, -h / 2 - 2.0))


def test_loaded_inside_corners_are_filleted():
    """Issue #114 (first pass): the shoulder's boss-to-plate and plate-to-cap corners and the thigh's plate-to-bar,
    bar-to-hub, web and cap corners carry fillets of FILLET_R (cylindrical or toroidal faces of that radius)."""
    from build123d import GeomType

    def fillets(solid):
        return sum(1 for f in solid.faces() if f.geom_type in (GeomType.CYLINDER, GeomType.TORUS)
                   and abs((getattr(f, "radius", None) or 0.0) - cad_leg.FILLET_R) < 1e-6)
    assert fillets(cad_leg.shoulder()) >= 5
    assert fillets(cad_leg.thigh()) >= 5


def test_servo_interface_matches_waveshare_drawing():
    """Issue #152: the servo case and frame holes follow Waveshare's ST3215 dimension drawing (45.22 x 24.72 mm, 32.0 mm
    between the faces, bottom frame holes 20.5 mm apart); the horn is to be checked on the real servo."""
    from erg import cad_l1
    length, width, height = cad_l1.SERVO
    assert abs(length - 45.22) < 0.05 and abs(width - 24.72) < 0.05 and height == 32.0
    (_, y0), (_, y1) = cad_leg.BOTTOM_FRAME_HOLES
    assert abs(abs(y0 - y1) - 20.5) < 1e-9


def test_print_parts_are_one_shell_and_above_the_mjf_minimum(parts):
    """Issue #155: JLC3DP's MJF refuses parts smaller than 2 x 2 x 10 mm (smallest, middle and largest side of the
    bounding box) and files with more than one shell. Every printed part of the test leg, the torso without its lid,
    and the lid pass both."""
    from erg import cad_l1
    every = dict(parts)
    every["torso"] = cad_leg.torso(with_lid=False)
    every["lid"] = cad_l1.lid()
    for name, s in every.items():
        assert len(s.solids()) == 1, (name, len(s.solids()))
        b = s.bounding_box().size
        small, mid, large = sorted((b.X, b.Y, b.Z))
        assert small >= 2.0 - 1e-6 and mid >= 2.0 and large >= 10.0, (name, round(small, 2), round(mid, 2), round(large, 2))
