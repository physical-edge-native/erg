"""Print-ready parts of the front-left leg of body L1 and its abduction servo's cradle (Issue #72), with build123d.

The layout CAD (erg/cad_l1.py, Issue #59) fixes where each part is and how much space it takes. This module draws the
details needed to print one leg for a test fit, on the same placements:

- **servo interfaces**: the four frame screw holes of each end cap (M2, countersunk so that no head stands out) with a
  notch for the raised plate on the servo's bottom face, and the horn screw patterns (M2.5, countersunk) with a centre
  hole on every part screwed to a horn;
- **knee**: an M3 screw through a 3 x 5 mm bronze sleeve in the shank, into a nut held in the thigh, so that the shank
  turns on the sleeve and the screw clamps only the sleeve;
- **push rod**: a crank on the knee servo's horn and a crank on the shank, each with a hole at radius CRANK (18 mm)
  for an M2 ball (nut in a hexagonal pocket on the back); a carbon-fibre tube between two M2 ball links, whose threaded
  M2 studs are glued into the tube's bore; the rod runs outside the knee screw's head, so that it never meets the knee
  hubs over the whole knee range (crank length and tube: the maintainer's choice of 2026-11-27);
- **foot**: a separate printed foot pushed onto the end of the shank and held by one M2 screw, with a pocket for the
  Omron D2GW-SC1L3M foot switch (slid in from the outer side, held by an M3 screw through its ear, lever out through
  a slot in the bottom; Issue #126), a cylindrical seat with a groove for a rubber cap over the 12 mm-radius sphere,
  and a hole for the switch's wires;
- **cable passages**: pairs of slots for cable ties on the thigh (ties go round the shank), and the opening in the
  torso's side wall around the abduction servo's near end;
- **print orientation**: every part has a flat face to lie on (PRINT_ORIENTATION), with no overhang larger than a
  short bridge.

Every dimension of the servo interface is a named parameter and marked "check on the real servo": the values are
those of the Feetech STS3215 (from the SO-ARM100 project's CAD model, read on 2026-11-25, as in the first body's
erg/frame.py), whose case the 12 V ST3215 is said to share; the ST3215's drawing is to be checked when it arrives.

Holes are drawn larger than the screw by the usual clearance plus 0.3 mm, because holes printed by fused-filament
printers come out smaller than drawn (as in the first body).

Units: millimetres. Frames as in erg/cad_l1.py.
"""

from math import cos, degrees, pi, sin
from pathlib import Path

from build123d import Box, Cone, Cylinder, Location, Part, Plane, Pos, Rot, Solid, export_step, export_stl, mirror

from erg import cad_l1 as L
from erg import design, knee_limit

# --- Servo interface (STS3215 case; check on the real servo) -------------------------------------------------------
# In the servo's frame (erg/cad_l1.servo): body centred on the origin, length along x, shaft along z at x = SHAFT,
# horn on +z ("top"), idler on -z ("bottom").
SERVO_LENGTH, SERVO_WIDTH, SERVO_HEIGHT = L.SERVO  # check on the real servo
SERVO_FACE = SERVO_HEIGHT / 2  # top and bottom faces at z = +-SERVO_FACE
HORN_HOLE_OFFSET = 4.9  # four horn screw holes at (+-4.9, +-4.9) around the shaft; check on the real servo
HORN_CENTRE_HOLE = 5.0  # clears the horn's centre screw head; check on the real servo
# Threaded (1.5 mm pilot) holes for the frame screws, in the top and bottom faces; check on the real servo.
TOP_FRAME_HOLES = ((-16.5, 10.2), (-16.5, -10.2))
BOTTOM_FRAME_HOLES = ((-20.3, 10.25), (-20.3, -10.25))  # 20.5 apart in Waveshare's ST3215 drawing (20.4 before; #152)
# Parts of the case standing out of the bottom face (x range, y range, z range); check on the real servo.
BOTTOM_PLATE = ((-17.5, -7.5), (-10.0, 10.0), (-17.7, -SERVO_FACE))
BOTTOM_CONNECTORS = ((-4.6, 1.4), (-8.6, 8.6), (-19.4, -SERVO_FACE))

# --- Screws and fits ---------------------------------------------------------------------------------------------
M2_HOLE = 2.5  # clearance for M2 (frame screws into the servo's pilot holes, ball studs, foot screw)
M2_CSK = 4.2  # countersink for an M2 flat head (3.8 mm head)
M2_NUT = 4.3  # across flats of the pocket for an M2 nut (4.0 mm)
M2_NUT_T = 1.8  # pocket depth (nut 1.6 mm)
HORN_SCREW_HOLE = 3.0  # clearance for the horn screws (M2.5); check on the real servo's horn screws
HORN_SCREW_CSK = 5.2  # countersink for an M2.5 flat head (5.0 mm head)
M3_HOLE = 3.5  # clearance for M3 (the foot switch's screw)
# Knee (the maintainer's decision of 2026-12-01, Issue #126): two flanged ball bearings F684 (4 x 9 x 4 mm, flange
# 10.3 x 1.0 mm), pressed into the shank's hub from both sides with their flanges outwards, on an M4 screw into a nut
# in the thigh's bar. A bought 4 x 6 x 0.5 mm shim on each side touches only the inner rings, so the screw clamps the
# inner rings to the thigh and the outer rings turn with the shank. Static rating about 225 N each, 450 N together,
# above the 400 N cap of the push rod (erg/knee_limit.py); check on the bearings bought.
BEARING_D, BEARING_B = 9.0, 4.0  # outer diameter and width (the flange is part of the width)
BEARING_FLANGE_D, BEARING_FLANGE_T = 10.3, 1.0
CRUSH_RIBS = 6  # ribs around each bearing's bore, pressed flat by the bearing (no reaming)
CRUSH_RIB_R = 0.5  # radius of each rib's half-cylinder
CRUSH_INTERFERENCE = 0.2  # how far each rib reaches inside the bearing's outer diameter; chosen from the test piece
CRUSH_RELIEF = 0.15  # the bore between the ribs is this much larger than the bearing
SHIM_T = 0.5  # 4 x 6 x 0.5 mm shim on each side
M4_HOLE = 4.5  # clearance for the knee screw (M4)
M4_NUT = 7.3  # across flats of the slot for the knee screw's M4 nut (7.0 mm)
M4_NUT_T = 3.5  # slot thickness (nut 3.2 mm)
KNEE_GAP = SHIM_T  # between the inner bearing's face and the thigh's knee hub: the shim

# --- Leg geometry (leg plane y = 0 in the thigh and shank frames, at body y = cad_l1.LEG_Y) ------------------------
CRANK = L.CRANK  # crank radius, both ends of the parallelogram
CRANK_PHASE = knee_limit.CRANK_PHASE  # direction of both cranks at zero knee angle, from the thigh's +z (rad)
BALL_Y = 7.0  # plane of the rod ends' pivots (outside the knee screw's head), where both eyes lie: the rod ends take
# little side load (50 N long-term), so the two eyes stay in one plane
# Push rod (the maintainer's choice of 2026-11-30, Issue #126): a ready-made aluminium crawler link between two igus
# KBRM-03 rod ends (female M3 thread), each on an M3 screw through its spherical ball into the crank. Dimensions from
# igus's data sheet (relayed in Issue #126, 2026-12-02); the link's size is erg/knee_limit.py's (check on the link).
ROD_END_B = 6.0  # width of the spherical ball, along the pivot (y)
ROD_END_C1 = 4.5  # width of the housing at the eye
ROD_END_D2 = 13.0  # outside diameter of the eye
ROD_END_H1 = 18.5  # from the eye's centre to the housing's thread end
ROD_END_COLLAR_D = 8.0  # the housing's collar at the thread end
ROD_END_BALL_D = 7.0  # outer diameter of the spherical ball (not in the data sheet; a stand-in for the overlap checks)
ROD_DENSITY = 2.70e-6  # kg/mm^3, aluminium
PIVOT_FACE_Y = BALL_Y - ROD_END_B / 2  # the face each ball sits on, on both cranks
PIVOT_BOSS_R = 3.0  # the shank's spacer under the ball: smaller than the ball, so the housing can tilt
PIVOT_NUT, PIVOT_NUT_T = 5.8, 2.7  # pocket for the M3 nut on each crank's back (nut 5.5 mm across flats, 2.4 mm)
SHANK_Y0, SHANK_Y1 = -3.0, 3.0  # the shank's faces: the two bearings' bodies (3 mm each besides their flanges)
# (it is printed lying on the y = SHANK_Y0 face)
KNEE_HUB_R = 7.5  # shank's knee hub
THIGH_HUB_R = 7.0  # thigh's knee hub
THIGH_HUB_Y0 = -13.3  # thigh's knee hub from here to the inner bearing's flange, less the shim
SHANK_W = 9.0  # shank link, fore and aft (its thickness across is SHANK_Y1 - SHANK_Y0)
HORN_PLATE_R = L.HORN_R + 1.0  # discs screwed to a horn
WALL = L.WALL  # end caps' wall (cad_l1); every other wall is at least MIN_WALL
MIN_WALL = 2.0

# --- Foot: Omron D2GW-SC1L3M (the maintainer's rule of 2026-11-30, the coordinator's answer of 2026-12-01; Issue #126)
# Sealed switch with an M3-screw ear, hinge lever, normally open, molded lead wires. Values from Omron's catalog
# CDLA-025 (p. 4 and 6, read by the coordinator from the maintainer's copy, Issue #126, 2026-12-01); the one value
# still marked STAND-IN is not given there. Check all on the real switch.
SWITCH_LENGTH = 13.9  # along x, with the M3 ear (body 8.3 plus the ear)
SWITCH_THICKNESS = 9.0  # across (y), over the 1.5 mm bosses on each side of the 6 mm body
SWITCH_HEIGHT = 12.0  # from the actuator face (the housing's top face) to the face the leads leave
# M3 hole in the ear: x from the switch's centre (STAND-IN: the ear's middle), height above the actuator face (the
# ear is 6 tall from the top face, the hole's centre 3.1 above the ear's lower edge: 2.9 from the top face)
SWITCH_EAR_HOLE = (4.15, 2.9)
LEAD_STRAIGHT = 5.0  # the leads run straight this far before they may bend (catalog)
# The hinge lever's actuation point, from the catalog's reference line, which is 3 mm below the top face (M3-mount
# column, p. 6): free position at most 10.05, operating position 8.05 +- 0.8, total travel position 3.6. As heights
# above the actuator face:
LEVER_FREE_REACH = 7.05
LEVER_OPERATE_REACH = 5.05  # nominal; the switch may operate anywhere from 4.25 to 5.85
LEVER_OPERATE_LATE = 4.25  # the latest it may operate (OP - 0.8): the travel the floor must give in the worst case
SWITCH_CLEARANCE = 0.2
SWITCH_FACE_BELOW = 1.0  # actuator face below the sphere's centre: high enough that the lever, resting free, stays
# inside the sphere above the pusher pin and its guide (see PIN_*); 2 mm walls need no more than 5.4 here
# Pusher pin (the coordinator's answer of 2026-12-02, Issue #126): the floor pushes the lever through the rubber cap
# with a printed pin sliding in a bore through the sole. Its head is a bar along the lever (the lever's actuation
# point is somewhere along it) that rests on the bore's ledge when the foot is unloaded, so the pin cannot fall out;
# loaded, the floor pushes the pin flush with the sole and its head presses the lever past its operating position.
PIN_D = 3.0  # the pin's stem
PIN_CLEARANCE = 0.3  # bore minus stem, on the diameter; chosen from the test piece (0.2, 0.3, 0.4)
PIN_HEAD = (13.0, 3.6, 1.5)  # the head's length along the lever (x), width (y, in the 4 mm lever slot) and height
PIN_REST_GAP = 0.3  # between the head and the lever's highest free position (catalog FP max)
PIN_TRAVEL = 3.8  # how far the pin stands out of the sole unloaded, and moves when pressed flush
PIN_GUIDE = 2.0  # length of the bore below the ledge (the sole's thickness under the head)
LEVER_SLOT_WIDTH = 4.0
WIRE_HOLE = 3.0
LEAD_FLOOR = 1.0  # wall between the leads' room above the switch and the socket's bottom
FOOT_R = L.FOOT_R
FOOT_SEAT = 24.0  # cylindrical seat above the sphere's equator: room for the switch, its straight leads and the
# shank's socket (was 10 for the SS-5GLD, 20 before the pusher pin); the shank's printed link is shorter by as much
CAP_GROOVE = (1.5, 0.6)  # groove in the seat (height, depth) for the cap's rim or a cable tie around it
FOOT_SOCKET_DEPTH = 7.0  # the shank's end goes this deep into the foot
FOOT_FIT = 0.2  # each side, between the shank's end and the foot's socket
WINDOW_Z = (-4.5, 15.0)  # lightening window's height range, from the sphere's centre (inside the rubber cap)
WINDOW_WIDTH = 18.0  # along x
FOOT_NECK = (12.0, 9.5)  # above this height over the sphere's centre, the seat narrows (45 degrees) to this radius
# around the shank's socket: the rubber cap does not reach so high, and the full radius there only adds mass
M3_CSK = 6.6  # countersink for an M3 flat head (6.0 mm head), the switch's screw

TIE_SLOT = (1.8, 3.0)  # cable-tie slots, in pairs: width along the part, length across

KNEE_Z = -L.THIGH  # knee pin in the thigh frame
KNEE_SERVO_Z = -L.KNEE_DOWN  # knee servo shaft in the thigh frame
ROD_LENGTH = L.THIGH - L.KNEE_DOWN  # between the ball centres (the parallelogram's long side)


# --- Helpers -----------------------------------------------------------------------------------------------------

def screw_cut(d: float, depth: float, csk: float | None = None) -> Solid:
    """A hole of diameter d from a face at z = 0 down to z = -depth (with 0.2 mm overlap at both ends), and a 90-degree
    countersink of diameter csk at the face."""
    cut = Pos(0, 0, -depth / 2) * Cylinder(d / 2, depth + 0.4)
    if csk:
        h = (csk - d) / 2
        cut += Pos(0, 0, -h / 2 + 0.1) * Cone(d / 2, csk / 2 + 0.1, h + 0.2)
    return cut


def hex_prism(across_flats: float, height: float) -> Solid:
    """A hexagonal prism along z, centred on the origin, with two flats normal to x."""
    big = 4 * across_flats
    out = Box(across_flats, big, height)
    for a in (60, 120):
        out = out & (Rot(0, 0, a) * Box(across_flats, big, height))
    return out


def horn_cut(thickness: float, csk: bool = True) -> Solid:
    """The horn screw pattern through a plate on a horn, in the horn's frame (shaft along z, horn face at z = 0, plate
    from z = 0 to z = thickness): four screw holes, countersunk on the far face, and the centre hole."""
    cut = Pos(0, 0, thickness / 2) * Cylinder(HORN_CENTRE_HOLE / 2, thickness + 0.4)
    for dx in (-HORN_HOLE_OFFSET, HORN_HOLE_OFFSET):
        for dy in (-HORN_HOLE_OFFSET, HORN_HOLE_OFFSET):
            cut += Pos(dx, dy, thickness) * screw_cut(HORN_SCREW_HOLE, thickness, HORN_SCREW_CSK if csk else None)
    return cut


def tie_slots(centre: tuple[float, float, float], pitch: float, depth: float) -> Solid:
    """A pair of cable-tie slots through a plate normal to y, `pitch` apart along x."""
    width, length = TIE_SLOT
    x, y, z = centre
    slot = Box(length, depth + 0.4, width)
    return Pos(x - pitch / 2, y, z) * slot + Pos(x + pitch / 2, y, z) * slot


def along_y(r: float, y0: float, y1: float, x: float = 0.0, z: float = 0.0) -> Solid:
    """A cylinder of radius r along y from y0 to y1, its axis at (x, z)."""
    return Pos(x, (y0 + y1) / 2, z) * (Rot(90, 0, 0) * Cylinder(r, abs(y1 - y0)))


FILLET_R = 1.0  # inside corners on load paths (Issue #114): radius of the fillet where two pieces of a part meet


def fillet_joints(solid: Solid, pairs, r: float = FILLET_R) -> Solid:
    """Round the inside corners where the pieces of each pair meet (Issue #114): the edges of `solid` that lie on the
    surfaces of both pieces. Called on the union of the pieces, before any hole is cut, so that holes, seats and
    mating faces keep their sharp edges. An edge that cannot take the radius is left sharp."""
    for a, b in pairs:
        edges = []
        for e in solid.edges():
            m = e.center()
            if _on_surface(a, m) and _on_surface(b, m):
                edges.append(e)
        if not edges:
            continue
        try:
            out = solid.fillet(r, edges)
            if out.is_valid:
                solid = out
                continue
        except Exception:  # noqa: BLE001 - OCCT refuses some edge sets as a whole; try them one by one
            pass
        for e in edges:
            try:
                out = solid.fillet(r, [x for x in solid.edges() if (x.center() - e.center()).length < 1e-6])
                if out.is_valid:
                    solid = out
            except Exception:  # noqa: BLE001
                pass
    return Part(solid.wrapped)  # keep the Part type of a union (its booleans return empty parts, not None)


def _on_surface(piece: Solid, point) -> bool:
    """Whether `point` lies on the boundary of `piece` (within 1e-4 mm)."""
    return min(f.distance_to(point) for f in piece.faces()) < 1e-4


def mass(solid: Solid) -> float:
    return solid.volume * L.DENSITY


# --- Servo ---------------------------------------------------------------------------------------------------------

def servo() -> Solid:
    """A servo's space in its own frame, with the raised plate and the cable connectors on its bottom face."""
    s = L.servo()
    for (x0, x1), (y0, y1), (z0, z1) in (BOTTOM_PLATE, BOTTOM_CONNECTORS):
        s += Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)
    return s


def end_cap_cuts() -> Solid:
    """What is cut from cad_l1.end_cap in the servo frame: the four frame screw holes, countersunk on the outside, and
    the notch in the bottom plate for the raised plate on the servo's bottom face."""
    outer = SERVO_FACE + WALL  # the cap's outer faces (cad_l1.end_cap)
    cut = None
    for x, y in TOP_FRAME_HOLES:
        c = Pos(x, y, outer) * screw_cut(M2_HOLE, WALL, M2_CSK)
        cut = c if cut is None else cut + c
    for x, y in BOTTOM_FRAME_HOLES:
        cut += Pos(x, y, -outer) * Rot(180, 0, 0) * screw_cut(M2_HOLE, WALL, M2_CSK)
    (x0, x1), (y0, y1), _ = BOTTOM_PLATE
    x0, y0, y1 = x0 - 0.3, y0 - 0.3, y1 + 0.3
    cut += Pos((x0 - 9.0) / 2, 0, -outer + WALL / 2) * Box(-9.0 - x0, y1 - y0, WALL + 1.0)
    return cut


def end_cap() -> Solid:
    """cad_l1's end cap with its screw holes."""
    return L.end_cap() - end_cap_cuts()


# --- Torso and its front-left cradle -------------------------------------------------------------------------------

def _mirrors(s: Solid) -> list[Solid]:
    return [s, mirror(s, Plane.XZ), mirror(s, Plane.YZ), mirror(mirror(s, Plane.XZ), Plane.YZ)]


def torso(with_lid: bool = True) -> Solid:
    """cad_l1's torso with the screw holes and notches in its four cradles (end caps of the abduction servos).
    with_lid=False leaves out the lid, which is printed as its own part (#155)."""
    h = L.SERVO[1] / 2 + 0.4 + 2.0  # the floor's and deck's outer faces (cad_l1.torso); the cradles stand 0.1 mm out
    out = L.torso(with_lid) & Box(400, 400, 2 * h)
    for c in _mirrors(L.abd_servo_loc() * (end_cap_cuts() + side_window())):
        out -= c
    return out


def side_window() -> Solid:
    """In the abduction servo's frame: the opening in the torso's side wall for the servo's near (shaft) end and for
    its horn and idler, which reach into cad_l1's side wall (the servo's end face is at HIP_Y + 10.1 mm and the horn's
    rim at HIP_Y + 10, the wall from HIP_Y + 9 to HIP_Y + 11). The horn turns, so it is given 0.5 mm all round."""
    m = 0.4
    x0 = SERVO_LENGTH / 2 - 2.0
    z0, z1 = -SERVO_FACE - L.IDLER_H - 0.5, SERVO_FACE + L.HORN_H + 0.5
    return Pos(x0 + 3.0, 0, (z0 + z1) / 2) * Box(6.0, SERVO_WIDTH + 2 * m, z1 - z0)


CRADLE_BOX = ((25.0, 66.0), (-0.5, 52.0), (-16.0, 16.0))  # the part of the torso printed for the test fit


def torso_cradle() -> Solid:
    """The front-left corner of the torso, around the abduction servo's cradle, to print for a test fit."""
    (x0, x1), (y0, y1), (z0, z1) = CRADLE_BOX
    # without the lid: its edge, 0.2 mm from the deck, fell inside the box as a second shell (JLC3DP's audit, #155)
    out = torso(with_lid=False) & (Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0))
    # cad_l1's floor, deck and walls end 0.2 mm behind the cradle's front face; bring them flush, so that the piece
    # lies flat on its front face
    front, cap_front = L.X_FACE - 0.5, L.X_FACE - 0.3
    edge = out & (Pos(front - 0.1, (y0 + y1) / 2, 0) * Box(0.2, y1 - y0, z1 - z0))
    return out + Pos(cap_front - front, 0, 0) * edge


# --- Shoulder (hip frame = body frame at zero abduction) ------------------------------------------------------------

SH_PLATE_X0 = L.X_FACE + 3.8  # the plate stands off the abduction horn by a boss of this length
SH_PLATE_X1 = L.X_FACE + 6.8  # and stays 0.25 mm behind the hip flexion servo's back face
SH_WINDOW = ((28.5, 48.0), (13.5, 33.0))  # lightening window in the plate (y range, z range)


def shoulder() -> Solid:
    """A boss and a plate on the abduction horn, rising to the cap on the hip flexion servo's upper end (as in
    cad_l1.shoulder), with the abduction horn's screw pattern and a lightening window."""
    hip_y = L.HIP_Y
    boss_length = SH_PLATE_X0 - L.X_FACE
    boss = Pos((L.X_FACE + SH_PLATE_X0) / 2, hip_y, 0) * (Rot(0, 90, 0) * Cylinder(HORN_PLATE_R, boss_length))
    y0, y1 = L.HIP_Y - 14.0, L.HIP_HORN_Y - 2.0
    t = SH_PLATE_X1 - SH_PLATE_X0
    top = L.SHAFT + SERVO_LENGTH / 2 + 5.0  # the cap's end wall's outer face (cad_l1.end_cap)
    bottom = -HORN_PLATE_R - 1.0
    plate = Pos((SH_PLATE_X0 + SH_PLATE_X1) / 2, (y0 + y1) / 2, (top + bottom) / 2) * Box(t, y1 - y0, top - bottom)
    (wy0, wy1), (wz0, wz1) = SH_WINDOW
    plate -= Pos((SH_PLATE_X0 + SH_PLATE_X1) / 2, (wy0 + wy1) / 2, (wz0 + wz1) / 2) * Box(t + 1, wy1 - wy0, wz1 - wz0)
    # the cap's back wall lies inside the plate, up to the cap's top, so the plate holds the cap without cad_l1's
    # bridge (which reached 1 mm into the servo)
    cap = L.hip_servo_loc() * end_cap()
    solid = fillet_joints(boss + plate + cap, [(boss, plate), (plate, cap)])
    horn = Location(Plane(origin=(L.X_FACE, hip_y, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))
    return solid - horn * horn_cut(SH_PLATE_X1 - L.X_FACE)


# --- Thigh (thigh frame: origin on the hip flexion shaft, y = 0 in the leg's plane) ---------------------------------

TH_HORN_Y = L.HIP_HORN_Y - L.LEG_Y  # hip flexion horn face
TH_PLATE_Y0 = TH_HORN_Y + 1.0  # the plate's inner face (cad_l1.thigh), a 1 mm boss off the horn
TH_PLATE_Y1 = TH_PLATE_Y0 + L.WALL
TH_PLATE_W = 16.0
KNEE_CAP_Y0 = L.KNEE_HORN_Y - design.SERVO_HORN * L.MM - L.LEG_Y - SERVO_FACE - WALL  # knee cap's inner face
TH_BAR = (10.0, 8.0)  # the bar under the knee servo out to the knee hub (along x, along z)
TH_WINDOWS = ((-34.0, -14.0), (-68.0, -46.0))  # lightening slots in the plate (z ranges), 8 mm wide


def thigh() -> Solid:
    """A disc on the hip flexion horn and a plate down to the knee (as cad_l1.thigh), a web joining the plate to the cap
    on the knee servo's upper end, the bar out to the knee hub with the knee screw's nut slot, and cable-tie slots."""
    disc = along_y(HORN_PLATE_R, TH_PLATE_Y0, TH_PLATE_Y1)
    z_top, z_bot = 0.0, KNEE_Z - TH_BAR[1] / 2
    plate = Pos(0, (TH_PLATE_Y0 + TH_PLATE_Y1) / 2, (z_top + z_bot) / 2) * Box(TH_PLATE_W, L.WALL, z_top - z_bot)
    cap = L.knee_servo_loc() * end_cap()
    # the web: from the plate's outer face to the knee cap's inner face, up the cap's length
    cap_z0 = -L.KNEE_DOWN + L.SHAFT + SERVO_LENGTH / 2 - 12.0
    cap_z1 = -L.KNEE_DOWN + L.SHAFT + SERVO_LENGTH / 2 + 5.0
    web = Pos(0, (TH_PLATE_Y0 + KNEE_CAP_Y0 + 0.2) / 2, (cap_z0 + cap_z1) / 2) * Box(
        SERVO_WIDTH + 2 * WALL, KNEE_CAP_Y0 + 0.2 - TH_PLATE_Y0, cap_z1 - cap_z0)
    web_low = Pos(0, (TH_PLATE_Y0 + TH_PLATE_Y1) / 2, (cap_z0 + z_top) / 2) * Box(TH_PLATE_W, L.WALL, cap_z0 - z_top)
    hub_y1 = SHANK_Y0 - BEARING_FLANGE_T - KNEE_GAP
    bar = Pos(0, (TH_PLATE_Y0 + THIGH_HUB_Y0) / 2, KNEE_Z) * Box(TH_BAR[0], THIGH_HUB_Y0 - TH_PLATE_Y0, TH_BAR[1])
    hub = along_y(THIGH_HUB_R, THIGH_HUB_Y0, hub_y1, z=KNEE_Z)
    solid = fillet_joints(disc + plate + cap + web + web_low + bar + hub,
                          [(plate, bar), (bar, hub), (plate, web), (web_low, web), (web, cap)])
    hip_horn = Location(Plane(origin=(0, TH_HORN_Y, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
    solid -= hip_horn * horn_cut(TH_PLATE_Y1 - TH_HORN_Y)  # TH_HORN_Y to TH_PLATE_Y0 is the spacer
    # knee screw: clearance through the hub and into the bar, the nut slot in the bar, open downwards
    pin = along_y(M4_HOLE / 2, THIGH_HUB_Y0 - 6.0, hub_y1 + 0.2, z=KNEE_Z)
    ny = THIGH_HUB_Y0 - 1.0 - M4_NUT_T / 2
    nut = Pos(0, ny, KNEE_Z) * (Rot(90, 0, 0) * hex_prism(M4_NUT, M4_NUT_T))
    nut += Pos(0, ny, KNEE_Z - TH_BAR[1] / 2) * Box(M4_NUT, M4_NUT_T, TH_BAR[1])
    solid -= pin + nut
    # the knee cap's bottom screws go through the web and the plate, from the plate's inner face
    solid -= L.knee_servo_loc() * knee_cap_bottom_screws()
    # lightening slots in the plate, behind the knee servo and lower down; cable-tie slots for the foot switch's wires
    for z0, z1 in TH_WINDOWS:
        solid -= Pos(0, (TH_PLATE_Y0 + TH_PLATE_Y1) / 2, (z0 + z1) / 2) * Box(TH_PLATE_W - 2 * 4.0, L.WALL + 1, z1 - z0)
    for z in (-40.0, -75.0):
        solid -= tie_slots((0, (TH_PLATE_Y0 + TH_PLATE_Y1) / 2, z), 9.0, L.WALL)
    return solid


def knee_cap_bottom_screws() -> Solid:
    """In the knee servo's frame: the bottom frame screws' holes from the thigh plate's inner face to the servo."""
    z_face = TH_PLATE_Y0 - (KNEE_CAP_Y0 + WALL + SERVO_FACE)  # the plate's inner face, in the servo's frame
    out = None
    for x, y in BOTTOM_FRAME_HOLES:
        c = Pos(x, y, z_face) * Rot(180, 0, 0) * screw_cut(M2_HOLE, -SERVO_FACE - z_face, M2_CSK)
        out = c if out is None else out + c
    return out


def thigh_spacer() -> Solid:
    """The 1 mm spacer between the hip flexion horn and the thigh, printed separately so that the thigh lies flat on
    its inner face."""
    disc = along_y(HORN_PLATE_R, TH_HORN_Y, TH_PLATE_Y0)
    hip_horn = Location(Plane(origin=(0, TH_HORN_Y, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
    return disc - hip_horn * horn_cut(TH_PLATE_Y0 - TH_HORN_Y, csk=False)


# --- Crank, rod and shank -------------------------------------------------------------------------------------------

def _crank_dir(knee: float) -> tuple[float, float]:
    a = CRANK_PHASE + knee
    return sin(a), cos(a)


def _pivot_cut(face_y: float, back_y: float) -> Solid:
    """At the crank's tip (x = 0, z = CRANK; the crank points +z): the hole for the M3 screw through the rod end's
    ball, from face_y through to back_y, and the nut pocket at back_y."""
    lo, hi = min(face_y, back_y), max(face_y, back_y)
    hole = Pos(0, (lo + hi) / 2, CRANK) * (Rot(90, 0, 0) * Cylinder(M3_HOLE / 2, hi - lo + 0.4))
    s = 1 if back_y > face_y else -1
    nut = Pos(0, back_y - s * (PIVOT_NUT_T / 2 - 0.1), CRANK) * (Rot(90, 0, 0) * hex_prism(PIVOT_NUT, PIVOT_NUT_T + 0.2))
    return hole + nut


CRANK_Y0 = L.KNEE_HORN_Y - L.LEG_Y  # the knee servo's horn face, in the thigh frame
CRANK_DISC_T = 3.0
CRANK_FACE_Y = PIVOT_FACE_Y  # the knee servo's crank carries the upper rod end's ball on this face
STUD_BOSS_R = 5.0  # wall around the M3 nut pocket at each crank's tip


def crank() -> Solid:
    """The crank on the knee servo's horn, in its own frame (shaft along y at the origin, horn face at y = CRANK_Y0,
    pointing +z): a disc on the horn and an arm to a boss at radius CRANK whose face carries the upper rod end."""
    y0, y1 = CRANK_Y0, CRANK_Y0 + CRANK_DISC_T
    disc = Pos(0, (y0 + y1) / 2, 0) * (Rot(90, 0, 0) * Cylinder(HORN_PLATE_R - 1.0, y1 - y0))
    arm = Pos(0, (y0 + y1) / 2, CRANK / 2) * Box(2 * STUD_BOSS_R, y1 - y0, CRANK)
    boss = Pos(0, (y0 + CRANK_FACE_Y) / 2, CRANK) * (Rot(90, 0, 0) * Cylinder(STUD_BOSS_R, CRANK_FACE_Y - y0))
    solid = disc + arm + boss
    horn = Location(Plane(origin=(0, y0, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
    return solid - horn * horn_cut(y1 - y0) - _pivot_cut(CRANK_FACE_Y, y0)


ROD_BODY_LENGTH = ROD_LENGTH - 2 * ROD_END_H1  # the link's body between the two housings' thread ends (40 mm)


def rod() -> Solid:
    """The crawler link's body, in the rod's frame (along z, the upper pivot at the origin, the lower at
    -ROD_LENGTH), between the two rod ends' thread ends. Bought; its threaded ends are inside the rod ends."""
    z0, z1 = -ROD_LENGTH + ROD_END_H1, -ROD_END_H1
    return Pos(0, 0, (z0 + z1) / 2) * Cylinder(knee_limit.ROD_BODY_D / 2, z1 - z0)


def rod_mass() -> float:
    """The push rod's bought parts (kg): the link's body (solid aluminium) and the two rod ends (design.ROD_END)."""
    return rod().volume * ROD_DENSITY + 2 * design.ROD_END


rod_buckling_load = knee_limit.rod_buckling_load
ROD_SAFETY = knee_limit.ROD_SAFETY
rod_force = knee_limit.rod_force
assert ROD_LENGTH == knee_limit.ROD_LENGTH and CRANK == knee_limit.CRANK * 1000


def rod_ends() -> Solid:
    """The two rod ends' space (eye, ball and housing to the thread end), in the rod's frame (for the overlap
    checks)."""
    out = None
    for zc, s in ((0.0, -1), (-ROD_LENGTH, 1)):
        eye = Pos(0, 0, zc) * (Rot(90, 0, 0) * Cylinder(ROD_END_D2 / 2, ROD_END_C1))
        ball = Pos(0, 0, zc) * (Rot(90, 0, 0) * Cylinder(ROD_END_BALL_D / 2, ROD_END_B))
        housing = Pos(0, 0, zc + s * ROD_END_H1 / 2) * Box(ROD_END_COLLAR_D, ROD_END_C1, ROD_END_H1)
        part = eye + ball + housing
        out = part if out is None else out + part
    return out


def crush_rib_bore(y0: float, y1: float, interference: float = CRUSH_INTERFERENCE) -> Solid:
    """The cut for a bearing's outer ring pressed into a printed bore, along y from y0 to y1 at x = z = 0: a bore
    CRUSH_RELIEF larger than the bearing, minus CRUSH_RIBS half-cylinder ribs that reach `interference` inside the
    bearing's outer diameter. Pressing the bearing in (by hand, with a vice) flattens the ribs; nothing is reamed."""
    r_bore = BEARING_D / 2 + CRUSH_RELIEF
    cut = along_y(r_bore, y0 - 0.2, y1 + 0.2)
    rib_axis = BEARING_D / 2 - interference + CRUSH_RIB_R  # the rib's inner edge at BEARING_D/2 - interference
    for k in range(CRUSH_RIBS):
        a = 2 * pi * k / CRUSH_RIBS
        cut -= along_y(CRUSH_RIB_R, y0 - 0.3, y1 + 0.3, x=rib_axis * cos(a), z=rib_axis * sin(a))
    return cut


def bearing_bore(y0: float, y1: float, interference: float = CRUSH_INTERFERENCE) -> Solid:
    """Both bearings' seats in a hub from y0 to y1 (the flanges stand outside the faces) and the screw's clearance."""
    return crush_rib_bore(y0, y1, interference) + along_y(M4_HOLE / 2, y0 - 1.0, y1 + 1.0)


COUPON_INTERFERENCES = (0.1, 0.2, 0.3)  # the test piece's three rib heights (Issue #126)
COUPON_PIN_D = 3.0  # the foot's pusher pin (PR #131): a 3 mm stem sliding in a bore through the sole
COUPON_PIN_CLEARANCES = (0.2, 0.3, 0.4)  # bore minus stem, on the diameter: the real print decides



def knee_coupon() -> Solid:
    """A test piece printed with the test leg, so that two fits are chosen from the real print: a bar with three
    bearing seats, one per rib height in COUPON_INTERFERENCES, each as thick as the shank's hub (the bearing should go
    in with a vice, without play and without cracking the seat); and, below them, three bores for the foot's pusher
    pin, one per clearance in COUPON_PIN_CLEARANCES (the printed pin should slide freely without rattling). Notches
    on the top and bottom edges count 1 to 3 for each."""
    t = SHANK_Y1 - SHANK_Y0
    pitch = BEARING_D + 6.0
    n = len(COUPON_INTERFERENCES)
    h = BEARING_D + 6.0
    bar = Pos(0, (SHANK_Y0 + SHANK_Y1) / 2, -4.0) * Box(n * pitch, t, h + 8.0)
    for i, inter in enumerate(COUPON_INTERFERENCES):
        x = (i - (n - 1) / 2) * pitch
        bar -= Pos(x, 0, 0) * crush_rib_bore(SHANK_Y0, SHANK_Y1, inter)
        # the rib height written as 1 to 3 notches on the top edge
        for j in range(i + 1):
            bar -= Pos(x - 1.5 * i + 3.0 * j, (SHANK_Y0 + SHANK_Y1) / 2, h / 2) * Box(1.0, t + 1, 1.6)
    for i, clearance in enumerate(COUPON_PIN_CLEARANCES):
        x = (i - (n - 1) / 2) * pitch
        bar -= Pos(x, 0, -h / 2 - 2.0) * along_y((COUPON_PIN_D + clearance) / 2, SHANK_Y0, SHANK_Y1)
        for j in range(i + 1):
            bar -= Pos(x - 1.5 * i + 3.0 * j, (SHANK_Y0 + SHANK_Y1) / 2, -h / 2 - 8.0) * Box(1.0, t + 1, 1.6)
    return bar


def shank() -> Solid:
    """In the shank frame (origin on the knee pin): the knee hub with the sleeve's bore and the screw head's
    counterbore (flush with the outer face), the link down to the foot (the switch's wires are held to it by cable
    ties around it) and the crank pointing +z (at CRANK_PHASE) with a spacer and the lower rod end's M3 screw hole. Printed lying on its inner
    face (y = SHANK_Y0)."""
    t = SHANK_Y1 - SHANK_Y0
    yc = (SHANK_Y0 + SHANK_Y1) / 2
    hub = Pos(0, yc, 0) * (Rot(90, 0, 0) * Cylinder(KNEE_HUB_R, t))
    z_end = foot_top() - FOOT_SOCKET_DEPTH + FOOT_FIT  # the link's end, inside the foot's socket
    link = Pos(0, yc, z_end / 2) * Box(SHANK_W, t, -z_end)
    arm = Pos(0, yc, CRANK / 2) * Box(2 * STUD_BOSS_R, t, CRANK)
    tip = Pos(0, yc, CRANK) * (Rot(90, 0, 0) * Cylinder(STUD_BOSS_R, t))
    spacer = Pos(0, (SHANK_Y1 + PIVOT_FACE_Y) / 2, CRANK) * (Rot(90, 0, 0) * Cylinder(PIVOT_BOSS_R, PIVOT_FACE_Y - SHANK_Y1))
    crank_part = Rot(0, degrees(CRANK_PHASE), 0) * (arm + tip + spacer - _pivot_cut(PIVOT_FACE_Y, SHANK_Y0))
    solid = hub + link + crank_part
    # knee: a crush-rib bore for a flanged bearing from each face, meeting in the middle
    solid -= bearing_bore(SHANK_Y0, SHANK_Y1)
    # the foot's screw across the link's end
    solid -= Pos(0, yc, FOOT_SCREW_Z) * (Rot(0, 90, 0) * Cylinder(M2_HOLE / 2, SHANK_W + 1))
    return solid


FOOT_SCREW_Z = -L.SHANK + FOOT_SEAT - 3.5  # the M2 screw that holds the foot, across x


def foot_top() -> float:
    return -L.SHANK + FOOT_SEAT


def switch_face() -> float:
    """z of the switch's actuator face (facing the sole) in the shank frame."""
    return -L.SHANK - SWITCH_FACE_BELOW


def switch_body() -> Solid:
    """The switch in its pocket, in the shank frame (for the overlap checks): actuator face down, ear on +x."""
    face = switch_face()
    return Pos(0, 0, face + SWITCH_HEIGHT / 2) * Box(SWITCH_LENGTH, SWITCH_THICKNESS, SWITCH_HEIGHT)


def pin_rest() -> tuple[float, float, float]:
    """z of the pusher pin's head top, the ledge it rests on, and its stem's lower end, unloaded (shank frame)."""
    head_top = switch_face() - (LEVER_FREE_REACH + PIN_REST_GAP)
    ledge = head_top - PIN_HEAD[2]
    return head_top, ledge, (-L.SHANK - FOOT_R) - PIN_TRAVEL


def pressed_lever_reach() -> float:
    """The lever's height above the actuator face when the floor has pushed the pin flush with the sole."""
    return LEVER_FREE_REACH + PIN_REST_GAP - PIN_TRAVEL


def foot_pin() -> Solid:
    """The pusher pin, unloaded, in the shank frame: a stem through the sole and a head bar under the lever."""
    head_top, ledge, bottom = pin_rest()
    hx, hy, hz = PIN_HEAD
    head = Pos(0, 0, head_top - hz / 2) * Box(hx, hy, hz)
    stem = Pos(0, 0, (ledge + bottom) / 2) * Cylinder(PIN_D / 2, ledge - bottom + 0.2)
    return head + stem


def lever_tip_below_sole(reach: float = LEVER_FREE_REACH) -> float:
    """How far the lever's tip stands out of the sphere's bottom (negative: inside) at a reach from the face."""
    return (-L.SHANK - FOOT_R) - (switch_face() - reach)


def foot() -> Solid:
    """In the shank frame: the sphere of radius FOOT_R at the shank's end and a cylindrical seat above it for the
    rubber cap (with a groove), a socket for the shank's end, the switch pocket with room for its straight leads above
    it (open on the outer side, +y, so that the switch slides in; the rubber cap closes it), an M3 screw through the
    switch's ear from the inner side (nut on the open side), the lever slot through the bottom and the wires' hole up
    to the top. Printed upside down, on its flat top."""
    zc = -L.SHANK
    top = foot_top()
    solid = Pos(0, 0, zc) * Solid.make_sphere(FOOT_R)
    solid += Pos(0, 0, (zc + top) / 2) * Cylinder(FOOT_R, top - zc)
    solid &= Pos(0, 0, top - 50) * Box(100, 100, 100)  # the sphere's top is inside the seat; cut at the seat's top
    nz, nr = FOOT_NECK
    taper = FOOT_R - nr
    keep = Pos(0, 0, zc + nz + taper / 2) * Cone(FOOT_R, nr, taper) + Pos(0, 0, (zc + nz + taper + top) / 2 + 0.5) * Cylinder(
        nr, top - (zc + nz + taper) + 1.0)
    solid -= Pos(0, 0, (zc + nz + top) / 2 + 0.5) * Cylinder(FOOT_R + 1, top - (zc + nz) + 1.0) - keep
    gz = zc + 2.5
    ring = Pos(0, 0, gz) * (Cylinder(FOOT_R + 1, CAP_GROOVE[0]) - Cylinder(FOOT_R - CAP_GROOVE[1], CAP_GROOVE[0]))
    solid -= ring
    # socket for the shank's end
    t = SHANK_Y1 - SHANK_Y0
    sd = FOOT_SOCKET_DEPTH
    socket = Box(SHANK_W + 2 * FOOT_FIT, t + 2 * FOOT_FIT, sd + 0.2)
    solid -= Pos(0, (SHANK_Y0 + SHANK_Y1) / 2, top - sd / 2 + 0.1) * socket
    solid -= Pos(0, 0, FOOT_SCREW_Z) * (Rot(0, 90, 0) * Cylinder(M2_HOLE / 2, 2 * FOOT_R + 2))
    # switch pocket with the leads' room above it, open on +y
    c = SWITCH_CLEARANCE
    face = switch_face()
    z0, z1 = face - c, top - sd - LEAD_FLOOR
    length, w = SWITCH_LENGTH + 2 * c, SWITCH_THICKNESS + 2 * c
    y_open = FOOT_R + 1.0
    solid -= Pos(0, (y_open - w / 2) / 2, (z0 + z1) / 2) * Box(length, y_open + w / 2, z1 - z0)
    # lever slot down to the pusher pin's ledge, then the pin's bore through the sole
    sole = zc - FOOT_R
    _, ledge, _ = pin_rest()
    solid -= Pos(0, 0, (ledge + z0) / 2) * Box(length, LEVER_SLOT_WIDTH, z0 - ledge + 0.2)
    solid -= Pos(0, 0, (sole - 1.0 + ledge) / 2) * Cylinder((PIN_D + PIN_CLEARANCE) / 2, ledge - sole + 1.2)
    # M3 screw through the ear, from the inner side (-y), countersunk
    ex, ez = SWITCH_EAR_HOLE
    ez += face
    r_out = (FOOT_R**2 - (ez + L.SHANK) ** 2 - ex**2) ** 0.5  # the sphere's surface on the screw's axis (-y side)
    sink = 0.6  # the countersink's face below the surface, so that the head stays inside the curved sphere
    solid -= Pos(ex, -r_out + sink, ez) * Rot(90, 0, 0) * screw_cut(M3_HOLE, r_out - sink - w / 2 + 1.0, M3_CSK)
    solid -= Pos(ex, -r_out - 1.0 + sink, ez) * (Rot(90, 0, 0) * Cylinder(M3_CSK / 2 + 0.1, 2.0))
    # lightening window through the inner side (-y) of the seat, beside the switch and its leads' room, open to the
    # outside (no closed cavity, so the powder or the slicer has a way out): keeps the foot and the shank within the
    # design's mass (erg/design.py SHANK_LINK); the rubber cap covers it
    wz0, wz1 = WINDOW_Z
    wy1 = -w / 2 - MIN_WALL
    window = Pos(0, (wy1 - FOOT_R - 1) / 2, zc + (wz0 + wz1) / 2) * Box(WINDOW_WIDTH, FOOT_R + 1 + wy1, wz1 - wz0)
    boss = Pos(ex, 0, ez) * (Rot(90, 0, 0) * Cylinder(M3_CSK / 2 + MIN_WALL, 2 * FOOT_R))
    solid -= window - boss
    # wires: up from the leads' room to the top, beside the socket
    wy = SHANK_Y1 + FOOT_FIT + MIN_WALL + WIRE_HOLE / 2
    solid -= Pos(0, wy, (z1 - 0.5 + top) / 2) * Cylinder(WIRE_HOLE / 2, top - z1 + 1.5)
    return solid


# --- Assembly ----------------------------------------------------------------------------------------------------

def leg_solids(abd: float = 0.0, flex: float = 0.0, knee: float = 0.0) -> dict[str, Solid]:
    """The front-left leg's parts, servos, ball links and switch, placed in the body frame at the given joint angles
    (radians), on cad_l1's placements."""
    hip = Pos(0, L.HIP_Y, 0) * Rot(degrees(abd), 0, 0) * Pos(0, -L.HIP_Y, 0)
    thigh_f = hip * Pos(L.HIP_X, L.LEG_Y, 0) * Rot(0, degrees(flex), 0)
    shank_f = thigh_f * Pos(0, 0, KNEE_Z) * Rot(0, degrees(knee), 0)
    sx, sz = _crank_dir(knee)
    upper = (CRANK * sx, BALL_Y, KNEE_SERVO_Z + CRANK * sz)
    rod_f = thigh_f * Pos(*upper)
    return {
        "shoulder": hip * shoulder(),
        "hip_servo": hip * (L.hip_servo_loc() * servo()),
        "thigh": thigh_f * (thigh() + thigh_spacer()),
        "knee_servo": thigh_f * (L.knee_servo_loc() * servo()),
        "crank": thigh_f * Pos(0, 0, KNEE_SERVO_Z) * Rot(0, degrees(knee + CRANK_PHASE), 0) * crank(),
        "rod": rod_f * (rod() + rod_ends()),
        "shank": shank_f * shank(),
        "foot": shank_f * foot(),
        "switch": shank_f * switch_body(),
        "foot_pin": shank_f * foot_pin(),
    }


def body_solids() -> dict[str, Solid]:
    return {"torso": torso(), "abd_servo": L.abd_servo_loc() * servo()}


# --- Print parts and export -----------------------------------------------------------------------------------------

def print_parts() -> dict[str, Solid]:
    """The printed parts of the test print, each in its own design frame."""
    return {"torso_cradle_fl": torso_cradle(), "shoulder": shoulder(), "thigh": thigh() + thigh_spacer(),
            "crank": crank(),
            "shank": shank(), "foot": foot(), "foot_pin": foot_pin(), "knee_coupon": knee_coupon()}


# Rotation that puts each part's chosen flat face on the bed (z = 0), as (rx, ry, rz) in degrees applied in that order.
PRINT_ORIENTATION = {
    "torso_cradle_fl": (0, 90, 0),  # front face on the bed: floor, deck, walls and the cradle's sleeve stand up
    "shoulder": (180, 0, 0),  # upside down, on the top of the cap, the bridge and the plate
    "thigh": (90, 0, 0),  # the spacer's face on the bed (MJF needs no flat face; the spacer is part of the thigh since #155)
    "crank": (90, 0, 0),  # the face on the horn on the bed
    "shank": (90, 0, 0),  # lying on its inner face
    "foot": (180, 0, 0),  # upside down, on its flat top
    "foot_pin": (180, 0, 0),  # on its head, the stem up
    "knee_coupon": (90, 0, 0),  # lying on a face, the bores upright like the shank's
}


def oriented(name: str, solid: Solid) -> Solid:
    """The part turned to its print orientation and moved onto the bed (lowest point at z = 0)."""
    rx, ry, rz = PRINT_ORIENTATION[name]
    s = Rot(0, 0, rz) * (Rot(0, ry, 0) * (Rot(rx, 0, 0) * solid))
    b = s.bounding_box()
    return Pos(-(b.min.X + b.max.X) / 2, -(b.min.Y + b.max.Y) / 2, -b.min.Z) * s


# The parts of each leg (Issue #122), without the test-print pieces (the torso cradle and the knee coupon).
LEG_PARTS = ("shoulder", "thigh", "crank", "shank", "foot", "foot_pin")


def is_mirrored(leg: str, name: str) -> bool:
    """Whether `leg`'s `name` is the mirror image of the front-left leg's. The right legs mirror the left across the
    robot's XZ plane (erg.design.leg_sign's y sign). The hind legs' shoulders are also mirrored front to back,
    because their abduction servos face backwards (the x sign); the thigh, crank, shank and foot depend on the side
    only, since every knee bends backwards. Two mirrors make a rotation, so the hind-right shoulder is the
    front-left's."""
    sx = 1 if leg[0] == "F" else -1
    sy = 1 if leg[1] == "L" else -1
    return (sx * sy if name == "shoulder" else sy) < 0


HOLDER_WALL = 1.0  # the holders' bottom and walls under the floor (MJF PA12, as the design's estimate)
HOLDER_RIM = 4.0  # the rims left round the converter holder's windows


def _under_floor_box(pos, size) -> tuple[float, float, float, float, float, float]:
    """(x0, x1, y0, y1, z0, z1) in mm of a holder box from erg.design (metres), its top at the floor's underside."""
    (x, y, _), (sx, sy, sz) = pos, size
    top = -(L.SERVO[1] + 0.8) / 2 - L.PANEL
    return (x * 1000 - sx * 500, x * 1000 + sx * 500, y * 1000 - sy * 500, y * 1000 + sy * 500, top - sz * 1000, top)


def converter_holder() -> Solid:
    """The 5 V converter's holder under the floor (#122; erg/design.py CONVERTER_SIZE, CONVERTER_POS): a bottom and
    three walls, open at the top (the floor closes it) and at the left end (+y), where the converter slides in as the
    battery does. The bottom and the long walls have windows inside 4 mm rims; a cable tie round the bottom's rim
    holds the converter."""
    x0, x1, y0, y1, z0, z1 = _under_floor_box(design.CONVERTER_POS, design.CONVERTER_SIZE)
    w = HOLDER_WALL
    outer = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2 + 0.05) * Box(x1 - x0, y1 - y0, z1 - z0 + 0.1)
    inner = Pos((x0 + x1) / 2, (y0 + y1) / 2 + w / 2 + 0.05, (z0 + z1) / 2 + w / 2 + 0.1) * Box(
        x1 - x0 - 2 * w, y1 - y0 - w + 0.1, z1 - z0 - w + 0.2)
    holder = outer - inner
    r = HOLDER_RIM
    cx, cy, cz = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
    # windows, leaving rims of HOLDER_RIM, to keep it light: in the bottom (a cable tie round a rim holds the
    # converter) and in the two long walls
    holder -= Pos(cx, cy, z0 + w / 2) * Box(x1 - x0 - 2 * r, y1 - y0 - 2 * r, w + 0.4)
    for x in (x0 + w / 2, x1 - w / 2):
        holder -= Pos(x, cy, cz) * Box(w + 0.4, y1 - y0 - 2 * r, z1 - z0 - 2 * r)
    return holder


def relay_holder() -> Solid:
    """The fuse and delay-off relay's holder under the floor (#122; erg/design.py RELAY_HOLDER_SIZE, _POS): a bottom
    and the two end walls (at -y and +y), open at the front, back and top; the module (40 x 30 x 15 mm assumed,
    standing on edge) is held by a cable tie through the slot in the bottom. Its real size is measured on arrival."""
    x0, x1, y0, y1, z0, z1 = _under_floor_box(design.RELAY_HOLDER_POS, design.RELAY_HOLDER_SIZE)
    w = HOLDER_WALL
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    bottom = Pos(cx, cy, z0 + w / 2) * Box(x1 - x0, y1 - y0, w)
    ends = [Pos(cx, y, (z0 + z1) / 2 + 0.05) * Box(x1 - x0, w, z1 - z0 + 0.1) for y in (y0 + w / 2, y1 - w / 2)]
    holder = bottom + ends[0] + ends[1]
    return holder - Pos(cx, cy, z0 + w / 2) * Box(3.0, 5.0, w + 0.4)


def print_torso() -> Solid:
    """The torso as it is printed (#122): cad_l1's closed torso without its lid, with the battery tray, the converter's
    holder and the fuse and relay's holder under the floor, and the four cradles' screw holes, notches and side
    windows of `torso`. Unlike `torso`, which is cut to the
    floor's and deck's outer faces for the test cradle, it keeps everything under the floor."""
    out = L.torso(with_lid=False) + converter_holder() + relay_holder()
    for c in _mirrors(L.abd_servo_loc() * (end_cap_cuts() + side_window())):
        out -= c
    return out


def torso_print_parts() -> dict[str, Solid]:
    """The torso's printed parts (#122), each centred on the bed: the torso (on its floor, the battery tray hanging
    down, so it is printed upside down: MJF needs no flat face), the lid, and the battery's spacer and clip."""
    parts = {"torso": print_torso(), "lid": L.lid(), "battery_spacer": L.battery_spacer(), "battery_clip": L.battery_clip()}
    out = {}
    for name, s in parts.items():
        b = s.bounding_box()
        out[name] = Pos(-(b.min.X + b.max.X) / 2, -(b.min.Y + b.max.Y) / 2, -b.min.Z) * s
    return out


def body_parts() -> dict[str, Solid]:
    """Every printed part of the four legs in its print orientation, named "<leg>_<part>" (FL_shoulder ... HR_foot_pin).
    A mirrored part is the front-left part, turned onto the bed, mirrored across the bed's vertical XZ plane (which
    keeps it lying on the same face) and centred again."""
    base = {name: oriented(name, solid) for name, solid in print_parts().items() if name in LEG_PARTS}
    out = {}
    for leg in ("FL", "FR", "HL", "HR"):
        for name in LEG_PARTS:
            s = base[name]
            if is_mirrored(leg, name):
                s = mirror(s, Plane.XZ)
                b = s.bounding_box()
                s = Pos(-(b.min.X + b.max.X) / 2, -(b.min.Y + b.max.Y) / 2, -b.min.Z) * s
            out[f"{leg}_{name}"] = s
    return out


def export_body(out: Path) -> dict[str, tuple[Path, Path, float]]:
    """Write every printed part of the body as STEP and STL: the four legs' (body_parts) and the torso's
    (torso_print_parts); returns {name: (step, stl, mass in kg)}."""
    out.mkdir(parents=True, exist_ok=True)
    result = {}
    for name, s in {**body_parts(), **torso_print_parts()}.items():
        step, stl = out / f"{name}.step", out / f"{name}.stl"
        export_step(s, str(step))
        export_stl(s, str(stl), tolerance=0.01, angular_tolerance=0.1)
        result[name] = (step, stl, mass(s))
    return result


def export(out: Path) -> dict[str, tuple[Path, Path, float]]:
    """Write each printed part as STEP and STL, in its print orientation; returns {name: (step, stl, mass in kg)}."""
    out.mkdir(parents=True, exist_ok=True)
    result = {}
    for name, solid in print_parts().items():
        s = oriented(name, solid)
        step, stl = out / f"{name}.step", out / f"{name}.stl"
        export_step(s, str(step))
        export_stl(s, str(stl), tolerance=0.01, angular_tolerance=0.1)
        result[name] = (step, stl, mass(solid))
    return result
