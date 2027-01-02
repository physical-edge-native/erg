"""Layout of the closed torso of body L1 (Issue #136; docs/design/2026-12-02-torso-layout.md): what goes where, as
boxes in the body frame (millimetres, x forward, y left, z up, origin at the torso's centre), so that the record's
claims can be checked: everything fits inside the torso without touching the abduction servos, the battery tray takes
the battery sizes the record states, and what stands on the lid stays out of the thighs' path in the righting
sequence. The printed torso itself (erg/cad_l1.py) is redrawn from this layout in a later step.
"""

from dataclasses import dataclass

from erg import cad_l1 as L
from erg import design

T = 1.5  # wall, floor and lid thickness (MJF PA12; erg/cad_l1.py PANEL)
LENGTH = 2 * (L.X_FACE - 0.5)  # 130.2, as the layout torso
WIDTH = 2 * (L.HIP_Y + 11.0)  # 102
INNER_H = L.SERVO[1] + 0.8  # 25.5 between floor and lid
FLOOR_Z = -INNER_H / 2  # the floor's upper face
LID_Z = INNER_H / 2  # the lid's lower face
SERVO_X0 = 29.2  # the abduction servos fill |x| >= this (and |y| from 4.9 to 50.1)

# Battery tray under the floor (the model's battery already hangs there: erg/design.py). The battery slides in from
# the robot's left side (+y) without tools and is held by a printed snap latch at the mouth; its lead comes out at
# the mouth, where it plugs into the body's XT60 lead. It is charged off the robot.
TRAY_INNER = (36.0, 92.0, 26.0)  # x, y, z: accepts packs up to 34 x 90 x 24 mm with 1 mm clearance on each side
TRAY_X = design.BATTERY_X * 1000  # the tray's centre in x, as the model's battery
BATTERY_MAX = (34.0, 90.0, 24.0)  # width (x), length (y), thickness (z) of the largest pack accepted
BATTERY_MIN_LENGTH = 60.0  # shorter packs need a printed spacer at the closed end


@dataclass(frozen=True)
class Item:
    name: str
    centre: tuple  # (x, y, z) mm
    size: tuple  # (x, y, z) mm


def _box(name, x0, x1, y0, y1, z0, z1):
    return Item(name, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0))


# Each leg's electronics in its quarter of the central bay (between the abduction servos): the servo bus adapter on
# the floor, the XIAO ESP32S3, its IMU and its 5 V regulator on a shelf above it. Sizes are the boards' outlines with
# room for connectors (Waveshare Bus Servo Adapter (A): about 42 x 28 x 12 mm with its screw terminal, a guess to be
# checked; XIAO ESP32S3 21 x 17.5; Adafruit LSM6DSOX 25.4 x 17.8; Pololu D24V10F5 12.7 x 17.8).
ADAPTER = (28.0, 42.0, 12.0)
SHELF_Z = FLOOR_Z + ADAPTER[2] + 1.0  # the shelf's lower face
SHELF_T = 1.2
BOARDS = (27.0, 42.0, 8.0)  # XIAO, IMU and regulator side by side on the shelf, with their headers
# Since #129 (a'), 2026-12-04: the per-leg regulators are gone (one shared 5 V converter, #126), so the hind legs'
# shelves hold only the XIAO and the IMU and start at |y| = HIND_SHELF_Y0, leaving the stop button's body room.
HIND_SHELF_Y0 = 12.0


def electronics() -> list[Item]:
    out = []
    for sx, front in ((1, "F"), (-1, "H")):
        for sy, left in ((1, "L"), (-1, "R")):
            x0, x1 = sorted((sx * 1.0, sx * (1.0 + ADAPTER[0])))
            y0, y1 = sorted((sy * 4.0, sy * (4.0 + ADAPTER[1])))
            out.append(_box(f"{front}{left}_adapter", x0, x1, y0, y1, FLOOR_Z, FLOOR_Z + ADAPTER[2]))
            if front == "H":  # out of the stop button's way, to the interior's side wall
                y0, y1 = sorted((sy * HIND_SHELF_Y0, sy * (WIDTH / 2 - T)))
            out.append(_box(f"{front}{left}_shelf", x0, x1, y0, y1, SHELF_Z, SHELF_Z + SHELF_T))
            z = SHELF_Z + SHELF_T
            out.append(_box(f"{front}{left}_boards", x0, x1, y0, y1, z, z + BOARDS[2]))
    return out


# On the lid: the emergency stop button (a latching 22 mm panel-mount mushroom button, option (c) of #129; its head
# about 30 mm across and 20 mm above the lid, a guess to be checked on the part bought) in the middle of the rear
# half, and the power switch beside it. Both stay inside LID_CLEAR, the region over the lid that the thighs never
# reach in the righting sequence (checked: up to 20 mm high over 110 x 98 mm).
LID_CLEAR = (110.0, 98.0, 20.0)
# The stop button (IDEC XA1E-BV3U02T-R, #129: 16.2 mm hole, 29 mm head, 23.9 mm deep behind its panel) stands on a
# printed collar ESTOP_COLLAR high, whose 2 mm top is its panel, so that its body ends above the hind adapters.
ESTOP_X = -15.0
ESTOP_COLLAR = 12.0  # mm above the lid
ESTOP_HEAD = 20.0  # the head's height above its panel (a guess, to check on the part bought)
ESTOP_DEPTH = 23.9
ESTOP_BODY = 22.0  # across the body and its tabs (a guess with margin)
ESTOP = _box("estop", ESTOP_X - 15.0, ESTOP_X + 15.0, -15.0, 15.0, LID_Z + T, LID_Z + T + ESTOP_COLLAR + ESTOP_HEAD)


def estop_body() -> Item:
    """The button's body under its panel (the collar's top), down to ESTOP_DEPTH."""
    z1 = LID_Z + T + ESTOP_COLLAR - 2.0
    h = ESTOP_BODY / 2
    return _box("estop_body", ESTOP_X - h, ESTOP_X + h, -h, h, z1 - ESTOP_DEPTH, z1)
SWITCH = _box("power_switch", -30.0, -10.0, 20.0, 35.0, LID_Z + T, LID_Z + T + 12.0)


# The head mount (Issue #149, maintainer's decision of 2026-12-03): a pad on the deck ahead of the lid opening with
# four M3 holes in a 30.5 mm square (the common hole pattern of small flight-controller boards) and M3 nuts slid
# into side pockets of the pad (the deck is only 0.4 mm above the abduction servos, so the nuts cannot go under it);
# a cable passage through the deck over the corridor between the front abduction servos, for the head's 5 V lead
# and its return from the front-left leg's shelf. What the head carries is not decided; until then the pad is bare
# and the passage is closed by a printed plug.
HEAD_HOLES = 30.5  # mm between hole centres, both ways
HEAD_PAD = (36.0, 36.0, 4.5)  # x, y, z: the pad's outline and height above the deck
HEAD_PAD_X = 40.0  # the pad's centre in x: between the lid opening's front (21) and x = 58; the thighs pass ahead of
# x = 60 over the deck's front corners in the righting sequence
HEAD_PASSAGE = (12.0, 8.0)  # x, y: a slot through the deck, over the corridor |y| < 4.9 between the front servos
HEAD_PASSAGE_X = 35.0
HEAD_LEAD_A = 2.0  # A: the head's lead (1.5-2 A asked on #149), from the shared 5 V converter's USB-C port
# The shared 5 V converter (maintainer's decision on #126, 2026-12-03): one iFlight PD100W (XT60 in; USB-A to the four
# leg boards, USB-C to the head; 72 x 27.5 x 20 mm, 48 g, sellers' figures), under the floor behind the battery tray,
# in a printed holder; its XT60 lead comes from a Y branch of the harness.
CONVERTER = (27.5, 72.0, 20.0)  # x, y, z
CONVERTER_X = -19.0  # its centre in x: behind the tray (x from -3 to 33)
HEAD_ALLOWANCE = 0.100  # kg (#125)


def head_pad() -> Item:
    x0, x1 = HEAD_PAD_X - HEAD_PAD[0] / 2, HEAD_PAD_X + HEAD_PAD[0] / 2
    z0 = LID_Z + T
    return _box("head_pad", x0, x1, -HEAD_PAD[1] / 2, HEAD_PAD[1] / 2, z0, z0 + HEAD_PAD[2])


def head_passage() -> Item:
    x0, x1 = HEAD_PASSAGE_X - HEAD_PASSAGE[0] / 2, HEAD_PASSAGE_X + HEAD_PASSAGE[0] / 2
    return _box("head_passage", x0, x1, -HEAD_PASSAGE[1] / 2, HEAD_PASSAGE[1] / 2, LID_Z, LID_Z + T)


def converter() -> Item:
    x0, x1 = CONVERTER_X - CONVERTER[0] / 2, CONVERTER_X + CONVERTER[0] / 2
    z1 = FLOOR_Z - T  # under the floor, as the battery tray
    return _box("converter_5v", x0, x1, -CONVERTER[1] / 2, CONVERTER[1] / 2, z1 - CONVERTER[2], z1)


def relay_holder() -> Item:
    """The fuse and delay-off relay's holder under the floor, behind the converter (#122; erg/design.py RELAY_HOLDER)."""
    (x, y, _), (sx, sy, sz) = design.RELAY_HOLDER_POS, design.RELAY_HOLDER_SIZE
    x, sx, sy, sz = x * 1000, sx * 1000, sy * 1000, sz * 1000
    z1 = FLOOR_Z - T
    return _box("relay_holder", x - sx / 2, x + sx / 2, -sy / 2, sy / 2, z1 - sz, z1)


def battery_tray() -> Item:
    x, (w, l, h) = TRAY_X, TRAY_INNER
    z1 = FLOOR_Z - T  # under the floor
    return _box("battery_tray", x - w / 2, x + w / 2, -l / 2, l / 2, z1 - h, z1)


def fits(item: Item, box: Item) -> bool:
    """Whether `item` lies inside `box` (both axis-aligned)."""
    return all(abs(item.centre[i] - box.centre[i]) + item.size[i] / 2 <= box.size[i] / 2 + 1e-9 for i in range(3))


def overlap(a: Item, b: Item) -> bool:
    return all(abs(a.centre[i] - b.centre[i]) < (a.size[i] + b.size[i]) / 2 - 1e-9 for i in range(3))


def interior() -> Item:
    return _box("interior", -LENGTH / 2 + T, LENGTH / 2 - T, -WIDTH / 2 + T, WIDTH / 2 - T, FLOOR_Z, LID_Z)


def abduction_servos() -> list[Item]:
    return [_box(f"abd_{sx}{sy}", *sorted((sx * SERVO_X0, sx * L.X_FACE)), *sorted((sy * 4.9, sy * 50.1)), -12.35, 12.35)
            for sx in (1, -1) for sy in (1, -1)]


def lid_clear() -> Item:
    return Item("lid_clear", (0.0, 0.0, LID_Z + T + LID_CLEAR[2] / 2), LID_CLEAR)
