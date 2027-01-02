"""Servo setup for assembly (Issue #121): find servos on the bus, set their ids, centre them, switch the torque off,
read them, and work out each joint's zero and sign for the leg firmware's `menuconfig`.

Used by `scripts/servo_bench.py` (commands scan, set-id, centre, torque-off, read, calibrate) through a pyserial port
on the servo bus adapter, or through erg.bench.SimServoPort in the tests (no hardware). Packets are erg.sts's, the same
as the leg firmware's.

- Ids: the servo of joint j of erg.robot.JOINT_NAMES has id j + 1 (FL_hip_abd 1 ... HR_knee 12), so that all twelve
  can share one bus (the central wiring) as well as three per leg. The leg firmware's menuconfig takes the three ids
  of its leg (`servo_id`, `menuconfig_lines`).
- Move (#87, the functional check on arrival): the servo moves to a given position within MOVE_RANGE at the same
  limited speed.
- Centre: the servo moves to its middle position (2048 steps) at a limited speed, so that the horn can be fitted with
  the joint at its zero angle, or close to it.
- Calibration: the leg firmware turns a servo position p into a joint angle as sign · (p − zero) · 2π/4096
  (`leg_joint_angle` in firmware/leg-esp32/main/leg.c). With the leg held in two known poses, A and B, and the
  positions read in each, `calibrate` finds sign and zero so that this formula gives the poses' angles, and checks
  that the two readings are as far apart as the angles say (a wrong servo, a slipped horn or a wrong pose shows up
  there). tests/test_servo_setup.py checks the result against the firmware's own C code.
"""

import math
from dataclasses import dataclass

from erg import robot, sts
from erg.bench import RAD_PER_STEP, Bench, BenchError

MIDDLE = 2048
CENTRE_SPEED = 400  # steps per second (about 0.6 rad/s) for centring
CENTRE_TOLERANCE = 8  # steps (0.7 degrees): centred when the position is this close to the middle
SPAN_TOLERANCE = 0.10  # calibration: the readings' distance may differ from the poses' by 10 % (plus 8 steps)
MENUCONFIG_JOINTS = {"hip_abd": "ABD", "hip_flex": "FLEX", "knee": "KNEE"}


def servo_id(joint: str) -> int:
    """The id of a joint's servo: 1 + its index in erg.robot.JOINT_NAMES."""
    return robot.JOINT_NAMES.index(joint) + 1


def leg_joints(leg: str) -> list[str]:
    if leg not in robot.LEGS:
        raise ValueError(f"leg must be one of {robot.LEGS}")
    return [f"{leg}_{j}" for j in robot.JOINTS_PER_LEG]


def answers(bench: Bench) -> bool:
    try:
        bench.ping()
        return True
    except (sts.ReplyError, BenchError):
        return False


def scan(port, ids=range(0, 253), echo: bool = False) -> list[int]:
    """The ids that answer a ping (253 is the highest id a servo can take; 254 is the broadcast id)."""
    return [i for i in ids if answers(Bench(port, i, echo=echo))]


def set_id(port, old: int, new: int, echo: bool = False) -> None:
    """Give the servo with id `old` the id `new`, kept after power-off: unlock the EEPROM, write the id, lock it
    again under the new id. Refuses if another servo already answers to `new`, or if no servo answers to `old`."""
    if not 0 <= new <= 253:
        raise ValueError("an id is 0-253")
    if new == old:
        return
    if answers(Bench(port, new, echo=echo)):
        raise BenchError(f"a servo already answers to id {new}; give one id at a time, with one servo on the bus")
    b = Bench(port, old, echo=echo)
    if not answers(b):
        raise BenchError(f"no servo answers to id {old}")
    b.write(sts.ADDR_LOCK, [0])
    b._send(sts.write(old, sts.ADDR_ID, [new]))  # the reply, if any, comes from the new id; not waited for
    b.sleep(0.01)
    nb = Bench(port, new, echo=echo)
    nb.write(sts.ADDR_LOCK, [1])
    if not answers(nb):
        raise BenchError(f"the servo did not answer to its new id {new}")


MOVE_RANGE = (1024, 3072)  # steps a functional check may move to: the middle +-90 degrees (#87)


def move(port, id_: int, target: int, speed: int = CENTRE_SPEED, timeout: float = 10.0, echo: bool = False) -> int:
    """Switch the torque on and move to `target` steps at `speed` steps per second; return the position reached.
    Raises if the target is not reached within `timeout` seconds (blocked, or out of power)."""
    b = Bench(port, id_, echo=echo)
    b.ping()
    b.write(sts.ADDR_TORQUE_ENABLE, [1])
    b.write(sts.ADDR_GOAL_POSITION, [target & 0xFF, target >> 8, 0, 0, speed & 0xFF, speed >> 8])
    t0 = b.clock()
    while True:
        s, _ = b.state()
        if abs(s.position - target) <= CENTRE_TOLERANCE:
            return s.position
        if b.clock() - t0 > timeout:
            raise BenchError(f"servo {id_} stopped at {s.position}, not at {target}")
        b.sleep(0.05)


def centre(port, id_: int, speed: int = CENTRE_SPEED, timeout: float = 10.0, echo: bool = False) -> int:
    """Switch the torque on and move to the middle position at `speed` steps per second; return the position
    reached. Raises if the middle is not reached within `timeout` seconds (blocked, or out of power)."""
    return move(port, id_, MIDDLE, speed, timeout, echo)


def torque_off(port, id_: int, echo: bool = False) -> None:
    Bench(port, id_, echo=echo).write(sts.ADDR_TORQUE_ENABLE, [0])


def read(port, id_: int, echo: bool = False) -> sts.State:
    s, _ = Bench(port, id_, echo=echo).state()
    return s


@dataclass(frozen=True)
class JointCal:
    zero: int  # servo steps at joint angle 0
    sign: int  # +1 or -1


def calibrate(position_a: int, angle_a: float, position_b: int, angle_b: float) -> JointCal:
    """Sign and zero of one joint from its servo positions in two poses of known joint angle (radians).

    sign: the direction in which the steps grow with the angle. zero: the step at angle 0, from pose A, rounded to
    a whole step (the firmware takes a whole number). Raises if the poses are too close to tell the sign, or if
    the readings' distance does not match the angles' (see SPAN_TOLERANCE)."""
    d_angle = angle_b - angle_a
    d_steps = position_b - position_a
    if abs(d_angle) < 0.2:
        raise ValueError("the two poses must differ by at least 0.2 rad in every joint")
    expected = abs(d_angle) / RAD_PER_STEP
    if abs(abs(d_steps) - expected) > SPAN_TOLERANCE * expected + CENTRE_TOLERANCE:
        raise ValueError(f"the readings are {abs(d_steps)} steps apart, the poses {expected:.0f}: check the servo, "
                         "its horn and the poses")
    sign = 1 if d_steps * d_angle > 0 else -1
    zero = math.floor(position_a - sign * angle_a / RAD_PER_STEP + 0.5)
    if not 0 <= zero <= 4095:
        raise ValueError(f"the zero ({zero}) is outside the servo's range: refit the horn nearer the middle")
    return JointCal(zero, sign)


def menuconfig_lines(leg: str, cals: dict[str, JointCal]) -> list[str]:
    """The leg firmware's settings (sdkconfig lines, `idf.py menuconfig` -> "erg leg") for one leg."""
    lines = [f"CONFIG_ERG_LEG_INDEX={robot.LEGS.index(leg)}"]
    for joint in leg_joints(leg):
        short = MENUCONFIG_JOINTS[joint.split("_", 1)[1]]
        lines.append(f"CONFIG_ERG_SERVO_ID_{short}={servo_id(joint)}")
    for joint in leg_joints(leg):
        short = MENUCONFIG_JOINTS[joint.split("_", 1)[1]]
        c = cals[joint]
        lines += [f"CONFIG_ERG_ZERO_{short}={c.zero}", f"CONFIG_ERG_SIGN_{short}={c.sign}"]
    return lines


# --- one command per servo, with a written result (Issue #240): the first thing run when the servos are on hand ---

SPARE_IDS = (13, 14)  # the two spare servos: ids after the twelve joints
CHECK_STEPS = 300  # steps (about 26 degrees) either side of the middle for the functional move
RESULT_COLUMNS = ("time_utc", "label", "id_before", "id_after", "voltage_v", "temperature_c", "error_bits",
                  "positions", "ok", "note")


def setup_one(port, label: str, echo: bool = False) -> dict:
    """Set up the one servo on the bus for `label` (a joint of erg.robot.JOINT_NAMES, or "spare13" / "spare14"):
    check that exactly one servo answers; read its voltage, temperature and error bits; give it the label's id; move
    it to the middle, CHECK_STEPS either side and back at the limited speed; switch its torque off. Returns the
    result as a row of RESULT_COLUMNS ("ok" is "yes" only if every step passed). Nothing here needs a leg: the
    servo turns freely, with nothing attached (horn off)."""
    import datetime

    row = {k: "" for k in RESULT_COLUMNS}
    row["time_utc"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    row["label"] = label
    if label.startswith("spare"):
        new = int(label[5:])
        if new not in SPARE_IDS:
            raise ValueError(f"a spare is spare13 or spare14, not {label}")
    else:
        new = servo_id(label)
    found = scan(port, echo=echo)
    if len(found) != 1:
        raise BenchError(f"{len(found)} servos answer ({found}); connect exactly one servo to the adapter")
    old = found[0]
    row["id_before"] = old
    s = read(port, old, echo=echo)
    row["voltage_v"] = "" if s.voltage is None else f"{s.voltage / 10:.1f}"
    row["temperature_c"] = "" if s.temperature is None else s.temperature
    row["error_bits"] = s.error
    set_id(port, old, new, echo=echo)
    row["id_after"] = new
    reached = []
    try:
        for target in (MIDDLE, MIDDLE + CHECK_STEPS, MIDDLE - CHECK_STEPS, MIDDLE):
            reached.append(move(port, new, target, echo=echo))
        ok, note = True, ""
    except BenchError as e:
        ok, note = False, str(e)
    finally:
        torque_off(port, new, echo=echo)
    row["positions"] = " ".join(map(str, reached))
    if ok and s.error:
        ok, note = False, f"error bits {s.error} at the first read"
    row["ok"] = "yes" if ok else "NO"
    row["note"] = note
    return row


# --- the position loop's gains (Issue #256): the L5 note's rule for the bench day (#253) changes the P register ---

GAIN_NAMES = ("p", "d", "i")  # erg.sts.ADDR_P_GAIN, +1, +2: one byte each, in the servo's EEPROM


def gains(port, id_: int, echo: bool = False) -> dict:
    """The servo's P, D and I registers."""
    g = Bench(port, id_, echo=echo).read(sts.ADDR_P_GAIN, 3)
    return dict(zip(GAIN_NAMES, g))


def set_gains(port, id_: int, echo: bool = False, **values) -> dict:
    """Write some of p, d and i (0-254 each) into the servo's EEPROM, kept after power-off: unlock, write, lock, and
    read back. Returns the registers read back; raises if they differ from what was written. The EEPROM wears with
    writes: change these a few times on the bench, never in a loop."""
    unknown = set(values) - set(GAIN_NAMES)
    if unknown or not values:
        raise ValueError(f"give some of {GAIN_NAMES}, not {sorted(unknown) or 'nothing'}")
    for k, v in values.items():
        if not 0 <= int(v) <= 254:
            raise ValueError(f"{k} must be 0-254, not {v}")
    b = Bench(port, id_, echo=echo)
    b.ping()
    b.write(sts.ADDR_LOCK, [0])
    try:
        for k, v in values.items():
            b.write(sts.ADDR_P_GAIN + GAIN_NAMES.index(k), [int(v)])
    finally:
        b.write(sts.ADDR_LOCK, [1])
    got = gains(port, id_, echo)
    wrong = {k: (v, got[k]) for k, v in values.items() if got[k] != int(v)}
    if wrong:
        raise BenchError(f"servo {id_} did not keep the gains (written, read back): {wrong}")
    return got
