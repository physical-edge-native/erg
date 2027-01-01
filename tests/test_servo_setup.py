"""Servo setup commands for assembly (Issue #121): erg/servo_setup.py and scripts/servo_bench.py.

Pass criteria (no hardware: erg.bench.SimServoPort, a simulated servo on a simulated bus):
- the packets the commands send (id write, EEPROM lock, torque, goal with a speed) are the protocol's: header, id,
  length, instruction, parameters and checksum byte for byte as built by hand from Feetech's packet rule, which
  tests/test_sts.py checks against the firmware's C code;
- ids follow erg.robot.JOINT_NAMES (FL_hip_abd 1 ... HR_knee 12);
- scan finds the servos that answer, and only those, on a bus of several simulated servos;
- set-id gives a servo its new id (it answers to the new id and not to the old), unlocks the EEPROM before and
  locks it after, and refuses when another servo already has the new id;
- centre brings a servo that starts away from the middle to within CENTRE_TOLERANCE steps of it;
- move brings a servo to a given position within MOVE_RANGE, and the script refuses positions outside it (#87);
- calibrate gives a zero and sign with which the firmware's own leg_joint_angle (C, compiled for the PC) returns the
  two poses' angles within half a step, for both signs; it refuses readings whose distance does not match the poses;
- the script's commands run with --sim and exit with 0;
- setup (Issue #240), one command per servo: with one simulated servo it gives the joint's id, moves to the middle
  and either side, switches the torque off, and adds one line per run to the result file (a header once); spares
  take ids 13 and 14; it refuses when no servo or two servos answer;
- gains (Issue #256): reads the P, D and I registers (Feetech's defaults 32, 32, 0 on the simulated servo); sets
  some of them with the EEPROM unlocked only around the writes (locked again after), reads them back, and refuses
  values outside 0-254 and unknown names; the script's command works with --sim.
"""

import struct
import subprocess
import sys
from pathlib import Path

import pytest

from erg import bench, robot, servo_setup, sts
from erg.bench import RAD_PER_STEP

ROOT = Path(__file__).resolve().parent.parent


class SimBus:
    """Several simulated servos on one bus: every packet reaches all of them; their replies are read in turn.
    The first servo's clock is the bus's; the others are kept in step with it."""

    def __init__(self, ids):
        self.servos = [bench.SimServoPort(bench.ServoParams(), servo_id=i) for i in ids]

    def clock(self):
        return self.servos[0].clock()

    def sleep(self, dt):
        for s in self.servos:
            s.sleep(dt)

    def reset_input_buffer(self):
        for s in self.servos:
            s.reset_input_buffer()

    def write(self, data):
        for s in self.servos:
            s.write(data)
        return len(data)

    def read(self, n):
        out = b""
        for s in self.servos:
            out += s.read(n - len(out))
        return out

    def close(self):
        pass


def by_hand(id_, inst, params):
    body = [id_, len(params) + 2, inst, *params]
    return bytes([0xFF, 0xFF, *body, ~sum(body) & 0xFF])


def test_packets():
    assert sts.write(1, sts.ADDR_LOCK, [0]) == by_hand(1, 0x03, [0x37, 0])
    assert sts.write(1, sts.ADDR_ID, [7]) == by_hand(1, 0x03, [0x05, 7])
    assert sts.write(7, sts.ADDR_TORQUE_ENABLE, [0]) == by_hand(7, 0x03, [0x28, 0])
    goal = [servo_setup.MIDDLE & 0xFF, servo_setup.MIDDLE >> 8, 0, 0, servo_setup.CENTRE_SPEED & 0xFF,
            servo_setup.CENTRE_SPEED >> 8]
    assert sts.write(7, sts.ADDR_GOAL_POSITION, goal) == by_hand(7, 0x03, [0x2A, *goal])


def test_ids_follow_the_joint_order():
    assert [servo_setup.servo_id(j) for j in robot.JOINT_NAMES] == list(range(1, 13))
    assert servo_setup.leg_joints("HR") == ["HR_hip_abd", "HR_hip_flex", "HR_knee"]


def test_scan_finds_the_servos_on_the_bus():
    bus = SimBus([2, 5, 9])
    assert servo_setup.scan(bus, range(0, 12)) == [2, 5, 9]


def test_set_id():
    port = bench.SimServoPort(bench.ServoParams(), servo_id=1)
    sent = []
    write = port.write
    port.write = lambda data: sent.append(bytes(data)) or write(data)
    servo_setup.set_id(port, 1, servo_setup.servo_id("FR_knee"))
    assert servo_setup.scan(port, range(0, 13)) == [6]
    writes = [p for p in sent if p[4] == sts.INST_WRITE]
    assert [(p[2], p[5], p[6]) for p in writes] == [(1, sts.ADDR_LOCK, 0), (1, sts.ADDR_ID, 6), (6, sts.ADDR_LOCK, 1)]
    assert port.regs[sts.ADDR_LOCK] == 1
    with pytest.raises(bench.BenchError):
        servo_setup.set_id(SimBus([1, 6]), 1, 6)  # 6 is taken


def test_centre_reaches_the_middle():
    port = bench.SimServoPort(bench.ServoParams(), servo_id=3, angle0=0.6)
    assert abs(servo_setup.read(port, 3).position - servo_setup.MIDDLE) > 300
    pos = servo_setup.centre(port, 3)
    assert abs(pos - servo_setup.MIDDLE) <= servo_setup.CENTRE_TOLERANCE


def test_move_reaches_a_position():
    """#87: the functional check moves each servo to a few positions."""
    port = bench.SimServoPort(bench.ServoParams(), servo_id=3)
    for target in (1536, 2560, 2048):
        pos = servo_setup.move(port, 3, target)
        assert abs(pos - target) <= servo_setup.CENTRE_TOLERANCE


@pytest.mark.parametrize("sign", [1, -1])
def test_calibration_matches_the_firmware(host, sign):
    zero_true = 1900
    poses = [(-1.54, -0.44), (0.3, 1.2), (0.0, -0.8)]
    lines, expect = [], []
    for a, b in poses:
        pa = round(zero_true + sign * a / RAD_PER_STEP)
        pb = round(zero_true + sign * b / RAD_PER_STEP)
        c = servo_setup.calibrate(pa, a, pb, b)
        assert c.sign == sign and abs(c.zero - zero_true) <= 1
        lines += [f"angle {c.zero} {c.sign} {pa}", f"angle {c.zero} {c.sign} {pb}"]
        expect += [a, b]
    for got, want in zip(host(lines), expect):
        angle = struct.unpack(">d", bytes.fromhex(got.strip()))[0]  # the host program prints a double's bits
        assert abs(angle - want) <= RAD_PER_STEP / 2 + 1e-12


def test_calibration_refuses_inconsistent_readings():
    with pytest.raises(ValueError):
        servo_setup.calibrate(2048, 0.0, 2100, 1.0)  # 52 steps for 1 rad (652 expected)
    with pytest.raises(ValueError):
        servo_setup.calibrate(2048, 0.0, 2050, 0.05)  # poses too close


def test_menuconfig_lines():
    cals = {j: servo_setup.JointCal(2000 + k, 1 - 2 * (k % 2)) for k, j in enumerate(servo_setup.leg_joints("HL"))}
    assert servo_setup.menuconfig_lines("HL", cals) == [
        "CONFIG_ERG_LEG_INDEX=2", "CONFIG_ERG_SERVO_ID_ABD=7", "CONFIG_ERG_SERVO_ID_FLEX=8", "CONFIG_ERG_SERVO_ID_KNEE=9",
        "CONFIG_ERG_ZERO_ABD=2000", "CONFIG_ERG_SIGN_ABD=1", "CONFIG_ERG_ZERO_FLEX=2001", "CONFIG_ERG_SIGN_FLEX=-1",
        "CONFIG_ERG_ZERO_KNEE=2002", "CONFIG_ERG_SIGN_KNEE=1"]


@pytest.mark.parametrize("args", [["scan", "--last", "3"], ["set-id", "--old", "1", "--new", "4"], ["centre", "--id", "1"],
                                  ["torque-off", "--id", "1"], ["read", "--id", "1"],
                                  ["move", "--id", "1", "--to", "1800"]])
def test_script_commands_with_the_simulated_servo(args):
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "servo_bench.py"), *args, "--sim"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_move_refuses_positions_outside_the_range():
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "servo_bench.py"), "move", "--id", "1", "--to", "100",
                        "--sim"], capture_output=True, text=True)
    assert r.returncode == 1 and "1024-3072" in r.stderr


def test_setup_one_servo_per_command(tmp_path):
    results = tmp_path / "servos.csv"
    for joint, want in (("FR_knee", 6), ("spare13", 13)):
        r = subprocess.run([sys.executable, str(ROOT / "scripts" / "servo_bench.py"), "setup", "--joint", joint,
                            "--results", str(results), "--sim"], capture_output=True, text=True)
        assert r.returncode == 0, r.stdout + r.stderr
        assert f"-> {want}" in r.stdout
    lines = results.read_text(encoding="utf-8").splitlines()
    assert lines[0].split(",") == list(servo_setup.RESULT_COLUMNS) and len(lines) == 3
    port = bench.SimServoPort(bench.ServoParams(), servo_id=1)
    row = servo_setup.setup_one(port, "HL_hip_flex")
    assert row["id_after"] == servo_setup.servo_id("HL_hip_flex") and row["ok"] == "yes"
    assert len(row["positions"].split()) == 4
    assert servo_setup.scan(port) == [servo_setup.servo_id("HL_hip_flex")]


def test_setup_refuses_other_than_one_servo(monkeypatch):
    port = bench.SimServoPort(bench.ServoParams(), servo_id=1)
    for found in ([], [1, 2]):
        monkeypatch.setattr(servo_setup, "scan", lambda *a, found=found, **k: found)
        with pytest.raises(bench.BenchError, match="exactly one"):
            servo_setup.setup_one(port, "FL_knee")
    with pytest.raises(ValueError):
        servo_setup.setup_one(port, "spare15")


def test_gains():
    port = bench.SimServoPort(bench.ServoParams(), servo_id=1)
    assert servo_setup.gains(port, 1) == {"p": 32, "d": 32, "i": 0}
    sent = []
    real_write = port.write

    def spy(data):
        sent.append(bytes(data))
        return real_write(data)

    port.write = spy
    assert servo_setup.set_gains(port, 1, p=22) == {"p": 22, "d": 32, "i": 0}
    writes = [p for p in sent if p[4] == sts.INST_WRITE]
    assert [(w[5], w[6]) for w in writes] == [(sts.ADDR_LOCK, 0), (sts.ADDR_P_GAIN, 22), (sts.ADDR_LOCK, 1)]
    assert port.regs[sts.ADDR_LOCK] == 1
    for bad in ({"p": 255}, {"p": -1}, {"q": 3}, {}):
        with pytest.raises(ValueError):
            servo_setup.set_gains(port, 1, **bad)


def test_gains_script():
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "servo_bench.py"), "gains", "--id", "1", "--p", "20",
                        "--sim"], capture_output=True, text=True)
    assert r.returncode == 0 and "P 32 D 32 I 0 -> P 20 D 32 I 0" in r.stdout, r.stdout + r.stderr
