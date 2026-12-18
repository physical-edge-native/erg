"""Layout-level code-CAD of body L1 (Issue #59), with build123d.

This first CAD of the redesign fixes **where every part is and how much space it takes**, so that the body can be
checked for collisions over the joint ranges and its printed masses estimated before anything is ordered. It is not
yet print-ready: screw holes, bearing pins, the push rod's ball joints and the switch pocket are drawn on these
placements in erg/cad_leg.py (Issue #72, one leg for a test print).

Parts, for the front-left leg (the others are mirror images), all PLA at full infill:

- **torso**: a floor and a deck joined by side walls, with a cradle for each abduction servo (shaft along x, horn at
  X_FACE), the battery lying across between the servos, and the electronics on the deck;
- **shoulder**: a plate on the abduction horn, in front of the torso, that holds the hip flexion servo by its far
  (upper) end;
- **thigh**: a plate on the hip flexion horn, a cap holding the knee servo by its far (upper) end, and a beam under the
  knee servo out to the knee pin in the leg's plane;
- **shank**: from the knee pin to the foot, with the crank that the push rod drives;
- **crank and rod**: a crank on the knee servo's horn and a rod parallel to the thigh to the shank's crank (a
  parallelogram, so the knee turns by the knee servo's angle).

Units: millimetres. Body frame as in erg/design.py (x forward, y left, z up, origin on the abduction shafts' plane).
"""

from math import degrees

from build123d import Box, Cylinder, Location, Plane, Polygon, Pos, Rot, Solid, extrude, mirror

from erg import design, knee_limit

MM = 1000.0
SERVO = (45.2, 24.7, 32.0)  # body length (x), width (y), height between the faces (z), in the servo's frame; height
# 32.0 from Waveshare's ST3215 drawing (31.8 before, from the STS3215 CAD; #152)
HORN_R, HORN_H = 10.0, design.SERVO_HORN * MM - SERVO[2] / 2  # horn disc radius; how far it stands off the face
IDLER_H = 1.8
DENSITY = 1.01e-6  # kg/mm^3, MJF PA12 (nylon), as ordered from an online service (the maintainer's decision of 2026-12-02,
# Issue #126); it was PLA at full infill (1.24e-6) until then
WALL = 2.5

HIP_X, HIP_Y = design.HIP_X * MM, design.HIP_Y * MM
X_FACE = design.X_FACE * MM
HIP_HORN_Y = design.HIP_HORN_Y * MM
KNEE_HORN_Y = design.KNEE_HORN_Y * MM
LEG_Y = (design.HIP_Y + design.LEG_OFFSET) * MM  # the leg's plane: knee pin, shank and foot
THIGH, SHANK = design.THIGH * MM, design.SHANK * MM
KNEE_DOWN = design.KNEE_SERVO_DOWN * MM
SHAFT = design.SERVO_SHAFT * MM
FOOT_R = design.FOOT_RADIUS * MM
CRANK = knee_limit.CRANK * MM  # crank radius, both ends of the parallelogram (18 mm; erg/knee_limit.py)


def servo() -> Solid:
    """A servo's space in its own frame: body centred on the origin, shaft along z at x = SHAFT, horn on +z."""
    body = Box(*SERVO)
    horn = Pos(SHAFT, 0, SERVO[2] / 2 + HORN_H / 2) * Cylinder(HORN_R, HORN_H)
    idler = Pos(SHAFT, 0, -SERVO[2] / 2 - IDLER_H / 2) * Cylinder(HORN_R, IDLER_H)
    return body + horn + idler


def end_cap(margin: float = 0.4) -> Solid:
    """A cap around the far end of a servo (x = -SERVO[0]/2), in the servo's frame, that holds it by four screws."""
    x0 = -SERVO[0] / 2
    outer = Pos(x0 + 6 - WALL, 0, 0) * Box(12 + 2 * WALL, SERVO[1] + 2 * WALL, SERVO[2] + 2 * WALL)
    inner = Pos(x0 + 6 + 0.5, 0, 0) * Box(13, SERVO[1] + 2 * margin, SERVO[2] + 2 * margin)
    return outer - inner


# --- Placements (front-left), as build123d Locations in the body frame -------------------------------------------

def abd_servo_loc() -> Location:
    """Shaft along +x with the horn face at X_FACE, body inwards along y, width along z."""
    return Location(Plane(origin=(X_FACE - design.SERVO_HORN * MM, HIP_Y - SHAFT, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))


def hip_servo_loc() -> Location:
    """In the hip frame at zero abduction (= body frame): shaft along +y at (HIP_X, *, 0), horn face at HIP_HORN_Y,
    body upwards."""
    return Location(Plane(origin=(HIP_X, HIP_HORN_Y - design.SERVO_HORN * MM, SHAFT), x_dir=(0, 0, -1), z_dir=(0, 1, 0)))


def knee_servo_loc() -> Location:
    """In the thigh frame (origin on the hip flexion shaft, axes as the body's at zero angles): shaft along +y,
    KNEE_DOWN below the hip flexion shaft, horn face at KNEE_HORN_Y, body upwards."""
    y = KNEE_HORN_Y - design.SERVO_HORN * MM - LEG_Y
    return Location(Plane(origin=(0, y, -KNEE_DOWN + SHAFT), x_dir=(0, 0, -1), z_dir=(0, 1, 0)))


# --- Parts -------------------------------------------------------------------------------------------------------

def torso(with_lid: bool = True) -> Solid:
    """The closed torso of Issue #136 (docs/design/2026-12-02-torso-layout.md, erg/torso_layout.py): floor and deck
    (2 mm) joined by side walls, a cap for each abduction servo, a lid in the deck's opening over the central bay
    (held by snap clips in the detailed design; here a plate with the stop button's and the switch's holes), four
    shelves for the electronics on posts from the floor, and the battery tray under the floor, open on the left
    side (+y) where the battery slides in. Until 2026-12-02 the floor and deck had windows instead."""
    from erg import torso_layout as TL

    t = PANEL
    length = 2 * (X_FACE - 0.5)
    width = 2 * (HIP_Y + 11.0)  # the abduction servos' outer sides at HIP_Y + 10.2
    h = SERVO[1] + 0.8
    plates = Pos(0, 0, -h / 2 - t / 2) * Box(length, width, t) + Pos(0, 0, h / 2 + t / 2) * Box(length, width, t)
    lid_x, lid_y = LID_OPENING
    plates -= Pos(LID_OPENING_X, 0, h / 2 + t / 2) * Box(lid_x, lid_y, t + 0.2)
    walls = Pos(0, width / 2 - t / 2, 0) * Box(length, t, h) + Pos(0, -width / 2 + t / 2, 0) * Box(length, t, h)
    solid = plates + walls
    cap = abd_servo_loc() * end_cap()
    for c in (cap, mirror(cap, Plane.XZ), mirror(cap, Plane.YZ), mirror(mirror(cap, Plane.XZ), Plane.YZ)):
        solid += c
    # shelves on two posts each, at the quarter's outer corners
    for it in TL.electronics():
        if it.name.endswith("_shelf"):
            (cx, cy, cz), (sx, sy, sz) = it.centre, it.size
            solid += Pos(cx, cy, cz) * Box(sx, sy, sz)
            post_h = cz - sz / 2 + h / 2
            for py in (cy - sy / 2 + 1.0, cy + sy / 2 - 1.0):
                px = cx + (sx / 2 - 1.0) * (1 if cx > 0 else -1)
                solid += Pos(px, py, -h / 2 + post_h / 2) * Box(2.0, 2.0, post_h)
    # battery tray: 1.5 mm side walls and end wall, a bottom with a window (6 mm rims), open at +y
    tw, tl, th = TL.TRAY_INNER
    tx, tt = TL.TRAY_X, TRAY_WALL
    z_top = -h / 2 - t
    outer = Pos(tx, -tt / 2, z_top - (th + tt) / 2) * Box(tw + 2 * tt, tl + tt, th + tt)
    inner = Pos(tx, tt / 2 + 0.1, z_top - th / 2) * Box(tw, tl + 0.2, th)
    window = Pos(tx, 0, z_top - th - tt / 2) * Box(tw - 12.0, tl - 12.0, tt + 0.4)
    solid += outer - inner - window
    solid -= clip_slots()
    solid = solid + head_pad() - head_passage_cut()
    return solid + lid() if with_lid else solid


# --- The battery's holders (Issue #136, option (A) of 2026-12-05) ------------------------------------------------
# The OVONIC 1300 mAh 3S pack (design.BATTERY_SIZE) is shorter and narrower than the tray. A printed spacer at the
# closed end and a printed clip at the mouth, whose tongue reaches in by as much, hold it centred along y; foam
# double-sided tape on the pack's side and top takes up the play across (x) and in height (z). The clip's two arms run
# on the outside of the tray's side walls and their barbs snap into slots in the walls.
HOLDER_WALL = 2.0  # the spacer's walls
HOLDER_CLEARANCE = 0.5  # between each holder and the pack or the tray, in total along y and on each side across
CLIP_PLATE = 2.0  # the clip's plate, outside the mouth
CLIP_ARM = (1.5, 9.5, 8.0)  # each arm: thickness (x), length (y) from the plate's inner face (short enough to stay clear of
# the 5 V converter behind the tray, which ends at y = 36 mm), height (z)
CLIP_BARB = (1.0, 3.0)  # how far the barb reaches into the wall's slot (x), its length along y
CLIP_RAMP = 2.0  # the barb's lead-in along y (a 27 degree ramp), so that pushing the clip in bends the arms outward;
# its face toward the mouth is square, so the clip stays until its arms are pried outward by hand
# Arm strain on snapping in: 1.5 t y / L^2 = 1.5 * 1.5 * 1.0 / 9.5^2 = 2.5 %, under the about 7 % design strain for
# MJF PA12 (docs/research/2026-12-05-snap-fits-in-mjf-pa12.md)
CLIP_GAP = 0.2  # between an arm and the tray's wall
CLIP_WINDOW = (20.0, 16.0)  # the plate's opening for the pack's leads (x, z)
CLIP_BAR = 3.0  # the tongue: two bars this wide (x), as tall as the window, on each side of it


def _tray():
    """The tray's inside in torso coordinates: x centre, y of the closed end's inner face and of the mouth, z of the
    inner bottom and top."""
    from erg import torso_layout as TL

    tw, tl, th = TL.TRAY_INNER
    z_top = -(SERVO[1] + 0.8) / 2 - PANEL
    y_end = TRAY_WALL / 2 + 0.1 - (tl + 0.2) / 2  # as the cut in torso()
    y_mouth = -TRAY_WALL / 2 + (tl + TRAY_WALL) / 2
    return TL.TRAY_X, tw, y_end, y_mouth, z_top - th, z_top


def holder_length() -> float:
    """How far the spacer and the clip's tongue each reach along y, to centre the pack in the tray."""
    _, _, y_end, y_mouth, _, _ = _tray()
    return ((y_mouth - y_end) - design.BATTERY_SIZE[1] * MM - HOLDER_CLEARANCE) / 2


def battery_spacer() -> Solid:
    """A frame at the tray's closed end: walls HOLDER_WALL thick around the tray's section, holder_length() long."""
    tx, tw, y_end, _, z0, z1 = _tray()
    L, c, w = holder_length(), HOLDER_CLEARANCE, HOLDER_WALL
    ox, oz = tw - 2 * c, (z1 - z0) - 2 * c
    frame = Box(ox, L, oz) - Box(ox - 2 * w, L + 0.2, oz - 2 * w)
    return Pos(tx, y_end + L / 2, (z0 + z1) / 2) * frame


def _pack_z() -> float:
    """The pack's centre height, lying on the tray's bottom."""
    _, _, _, _, z0, _ = _tray()
    return z0 + design.BATTERY_SIZE[2] * MM / 2


def _arm_z() -> float:
    _, _, _, _, z0, z1 = _tray()
    return (z0 + z1) / 2


def battery_clip() -> Solid:
    """The clip at the tray's mouth: a plate over the mouth with an opening for the leads, a tongue of two bars that
    reaches holder_length() in and presses the pack's end, and two arms outside the side walls with barbs."""
    tx, tw, _, y_mouth, z0, z1 = _tray()
    t, L = TRAY_WALL, holder_length()
    at, al, ah = CLIP_ARM
    half_out = tw / 2 + t + CLIP_GAP + at  # the arms' outer faces
    pz = _pack_z()
    plate_h = (z1 - z0) + t
    plate = Pos(tx, y_mouth + CLIP_PLATE / 2, z1 - plate_h / 2) * Box(2 * half_out, CLIP_PLATE, plate_h)
    wx, wz = CLIP_WINDOW
    plate -= Pos(tx, y_mouth + CLIP_PLATE / 2, pz) * Box(wx, CLIP_PLATE + 0.2, wz)
    for sx in (-1, 1):
        xb = tx + sx * (wx / 2 + CLIP_BAR / 2)
        plate += Pos(xb, y_mouth - L / 2, pz) * Box(CLIP_BAR, L, wz)  # tongue bar
        xa = tx + sx * (half_out - at / 2)
        plate += Pos(xa, y_mouth - al / 2, _arm_z()) * Box(at, al, ah)  # arm, outside the wall
        bx, bl = CLIP_BARB
        xa_in = tx + sx * (half_out - at)  # the arm's inner face
        y0 = y_mouth - al  # the arm's far end
        pts = [(xa_in, y0), (xa_in - sx * bx, y0 + CLIP_RAMP), (xa_in - sx * bx, y0 + bl), (xa_in, y0 + bl)]
        barb = extrude(Polygon(*pts, align=None), amount=ah / 2, both=True)
        plate += Pos(0, 0, _arm_z()) * barb  # barb with its lead-in, into the wall's slot
    return plate


def clip_slots() -> Solid:
    """The slots in the tray's side walls that the clip's barbs snap into (0.2 mm larger than the barbs)."""
    tx, tw, _, y_mouth, _, _ = _tray()
    t, (_, al, ah), (bx, bl) = TRAY_WALL, CLIP_ARM, CLIP_BARB
    cut = None
    for sx in (-1, 1):
        box = Pos(tx + sx * (tw / 2 + t / 2), y_mouth - al + bl / 2, _arm_z()) * Box(t + 0.4, bl + 0.4, ah + 0.4)
        cut = box if cut is None else cut + box
    return cut


M3_HOLE = 3.4  # clearance hole for M3 (MJF prints holes close to size)
M3_NUT_SLOT = (5.8, 2.7)  # an M3 nut (5.5 across flats, 2.4 thick) slides in sideways: slot width, height


def head_pad() -> Solid:
    """The head mount of Issue #149 on the deck: a block with four M3 holes in a HEAD_HOLES square, each with a
    side pocket open towards the nearer side (+y or -y) that takes an M3 nut, so a head screws on without glue,
    heat-set inserts or drilling (#126)."""
    from erg import torso_layout as TL

    item = TL.head_pad()
    pad = Pos(*item.centre) * Box(*item.size)
    z_slot = item.centre[2] - item.size[2] / 2 + 1.0 + M3_NUT_SLOT[1] / 2  # 1 mm of pad under the nut
    for sx in (1, -1):
        for sy in (1, -1):
            hx, hy = TL.HEAD_PAD_X + sx * TL.HEAD_HOLES / 2, sy * TL.HEAD_HOLES / 2
            pad -= Pos(hx, hy, item.centre[2]) * Cylinder(M3_HOLE / 2, item.size[2] + 0.4)
            y_in = abs(hy) - M3_NUT_SLOT[0] / 2  # the slot runs from the nut's inner side out through the pad's side
            span = item.size[1] / 2 + 0.2 - y_in
            pad -= Pos(hx, sy * (y_in + span / 2), z_slot) * Box(M3_NUT_SLOT[0], span, M3_NUT_SLOT[1])
    return pad


def head_passage_cut() -> Solid:
    """The cable passage of Issue #149 through the deck and the pad, over the corridor between the front abduction
    servos: the head's lead comes up under the head."""
    from erg import torso_layout as TL

    item = TL.head_passage()
    z0, z1 = item.centre[2] - item.size[2] / 2 - 0.2, TL.LID_Z + TL.T + TL.HEAD_PAD[2] + 0.2
    return Pos(item.centre[0], item.centre[1], (z0 + z1) / 2) * Box(item.size[0], item.size[1], z1 - z0)


PANEL = 1.5  # floor, deck, side walls and lid (MJF PA12; was 2 mm in PLA with windows); the servo caps are unchanged
TRAY_WALL = 1.5  # the battery tray's walls and bottom
LID_OPENING = (54.0, 94.0)  # the deck's opening over the central bay (x, y), closed by the lid
LID_OPENING_X = -6.0  # its centre in x: 6 mm back from the middle since #149, to leave room for the head pad in front
LID_CLEARANCE = 0.2  # each side, between the lid and the opening
LID_RIM = (1.5, 0.5)  # a rim under the lid's edge (width, depth below the deck): with it the lid is 2.0 mm deep, the
# smallest side JLC3DP's MJF accepts (#155); it also locates the lid in the opening
ESTOP_HOLE = 16.3  # the IDEC XA's 16.2 mm hole, +0.1 for MJF, which prints holes close to size (#173; 16.5 with the
# FDM allowance before, 22.5 for a 22 mm button before #129)
ESTOP_COLLAR_D = (32.0, 25.0)  # the collar's outer and inner diameters (the inner one clears the body and its tabs)
SWITCH_HOLE = 12.5  # a 12 mm panel-mount switch (placeholder until the switch is chosen in #129)


def lid() -> Solid:
    """The lid in the deck's opening, with the stop button's and the power switch's holes (erg/torso_layout.py)."""
    from erg import torso_layout as TL

    t = PANEL
    h = SERVO[1] + 0.8
    lx, ly = (v - 2 * LID_CLEARANCE for v in LID_OPENING)
    plate = Pos(LID_OPENING_X, 0, h / 2 + t / 2) * Box(lx, ly, t)
    rw, rd = LID_RIM
    plate += Pos(LID_OPENING_X, 0, h / 2 - rd / 2) * (Box(lx, ly, rd) - Box(lx - 2 * rw, ly - 2 * rw, rd + 0.2))
    # the stop button's collar (#129): a tube on the lid with a 2 mm top that is the button's panel
    ex, (do, di), c = TL.ESTOP_X, ESTOP_COLLAR_D, TL.ESTOP_COLLAR
    plate += Pos(ex, 0, h / 2 + t + c / 2) * (Cylinder(do / 2, c) - Pos(0, 0, -1.0) * Cylinder(di / 2, c - 2.0 + 0.01))
    plate -= Pos(ex, 0, h / 2 + t + c - 1.0) * Cylinder(ESTOP_HOLE / 2, 2.4)
    plate -= Pos(ex, 0, h / 2 + t / 2) * Cylinder(di / 2, t + 0.4)  # the lid is open under the collar
    plate -= Pos(TL.SWITCH.centre[0], TL.SWITCH.centre[1], h / 2 + t / 2) * Cylinder(SWITCH_HOLE / 2, t + 0.4)
    return plate


def shoulder() -> Solid:
    """On the abduction horn (in the hip frame = body frame at zero abduction): a plate in front of X_FACE around the
    abduction shaft, rising to the cap that holds the hip flexion servo's upper end."""
    x = X_FACE + HORN_H + 2.0  # just in front of the horn
    y0, y1 = HIP_Y - 14.0, HIP_HORN_Y - 2.0  # stays inside the thigh's inner plate
    plate = Pos(x + WALL / 2, (y0 + y1) / 2, 12) * Box(WALL, y1 - y0, 60)
    cap = hip_servo_loc() * end_cap()
    bridge = Pos((x + HIP_X - SERVO[1] / 2) / 2 + 1, HIP_HORN_Y - design.SERVO_HORN * MM, 12 + SERVO[0] / 2 + 2) * Box(
        HIP_X - SERVO[1] / 2 - x + 2, SERVO[2] + 2 * WALL, 2 * WALL)
    return plate + cap + bridge


def thigh() -> Solid:
    """In the thigh frame: a plate on the hip flexion horn down to the knee, the cap on the knee servo's upper end,
    and a bar at the knee from the plate out to the knee pin in the leg's plane."""
    y_plate = HIP_HORN_Y + 1.0 - LEG_Y  # inner plate's inner face, relative to the leg's plane
    plate = Pos(0, y_plate + WALL / 2, -THIGH / 2 + 6) * Box(16, WALL, THIGH + 12)
    cap = knee_servo_loc() * end_cap()
    span = -y_plate - WALL  # from the inner plate out to the knee hub, under the knee servo
    bar = Pos(0, y_plate + WALL + span / 2, -THIGH) * Box(10, span, 8)
    hub = Pos(0, -3, -THIGH) * (Rot(90, 0, 0) * Cylinder(7, 6))
    return plate + cap + bar + hub


def shank() -> Solid:
    """In the shank frame (origin on the knee pin, in the leg's plane): a link to the foot sphere, and the crank."""
    link = Pos(0, 3, -SHANK / 2) * Box(10, 5, SHANK)
    hub = Pos(0, 3, 0) * (Rot(90, 0, 0) * Cylinder(7, 6))
    foot = Pos(0, 3, -SHANK) * Solid.make_sphere(FOOT_R)
    crank = Pos(0, 7, CRANK / 2) * Box(8, 4, CRANK + 6)
    return link + hub + foot + crank


def crank_and_rod_mass() -> float:
    """The layout's push rod mass (kg): its crank at the printed density, and the bought link and rod ends
    (erg/design.py), which are not printed (Issue #126)."""
    y = KNEE_HORN_Y + 3.0 - LEG_Y
    crank = Pos(0, y + 2, -KNEE_DOWN + CRANK / 2) * Box(8, 4, CRANK + 6)
    return mass(crank) + design.ROD_LINK + 2 * design.ROD_END


def crank_and_rod(knee_angle: float = 0.0) -> Solid:
    """In the thigh frame: the crank on the knee servo's horn and the rod down to the shank's crank, parallel to the
    thigh."""
    y = KNEE_HORN_Y + 3.0 - LEG_Y
    crank = Pos(0, y + 2, -KNEE_DOWN + CRANK / 2) * Box(8, 4, CRANK + 6)
    rod = Pos(0, y + 6, -(KNEE_DOWN + THIGH) / 2 + CRANK) * Box(5, 4, THIGH - KNEE_DOWN)
    return crank + rod


def mass(solid: Solid) -> float:
    return solid.volume * DENSITY


# --- Assembly ----------------------------------------------------------------------------------------------------

def leg_solids(abd: float = 0.0, flex: float = 0.0, knee: float = 0.0) -> dict[str, Solid]:
    """The front-left leg's parts and servos placed in the body frame at the given joint angles (radians)."""
    hip = Pos(0, HIP_Y, 0) * Rot(degrees(abd), 0, 0) * Pos(0, -HIP_Y, 0)
    thigh_f = hip * Pos(HIP_X, LEG_Y, 0) * Rot(0, degrees(flex), 0)
    shank_f = thigh_f * Pos(0, 0, -THIGH) * Rot(0, degrees(knee), 0)
    return {
        "shoulder": hip * shoulder(),
        "hip_servo": hip * (hip_servo_loc() * servo()),
        "thigh": thigh_f * thigh(),
        "knee_servo": thigh_f * (knee_servo_loc() * servo()),
        "rod": thigh_f * crank_and_rod(),
        "shank": shank_f * shank(),
    }


def body_solids() -> dict[str, Solid]:
    return {"torso": torso(), "abd_servo": abd_servo_loc() * servo()}
