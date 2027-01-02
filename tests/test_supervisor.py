"""The leg's supervisor (Issue #233): erg/supervisor.py and the leg firmware's supervisor.c.

Pass criteria:
- the C supervisor gives the same outputs as Python, bit for bit (state, reason, stop flag, the three velocity
  doubles, last seq, last mode, mode-ignored flag, discards), every period over 40 random runs of 400 periods. The
  runs hold valid, repeated, reordered, corrupted, foreign and unknown packets, stops, missing alive messages, button
  bounces, low voltage, missing, flagging and invalid neighbours, and the firmware's own damp and fault conditions;
- the stop rules are those of erg.stop_logic, unchanged: the constants of supervisor.h equal stop_logic's, and the
  velocity limits equal erg.env.COMMAND_MAX;
- in the same random runs, in both:
  - a stop from the PC damps the leg in the period it arrives, in every state but off (and fault), whatever its seq;
  - the velocity for the policy is zero outside walking, and within COMMAND_MAX;
  - damping is left only in a period with a reset, to lying (or standing up, if a "stand" follows the reset in the
    same period, never further), and fault is never left;
- a leg in `off` keeps its servos' torque off (the `torque` output) and its velocity zero whatever arrives, in 300
  random periods of every message type, sender, seq and input condition; only a "ready" the stop logic allows leaves
  it (the coordinator's addition, 2027-01-01);
- scripted cases: the start-up chain off -> lying -> standing up -> standing -> walking; velocity is used only while
  walking; a stop older than the last seq still stops; a repeat is not acted on twice; a reset is refused while the
  button is open and accepted once it is closed; an alive timeout after 15 periods; the seq counter wraps.

Written with an AI assistant.
"""

import re
import struct
from pathlib import Path

import numpy as np

from erg import env
from erg import messages as M
from erg import stop_logic
from erg import supervisor as S

ROOT = Path(__file__).resolve().parent.parent
NEIGHBOURS = (1, 2)


def _h(d: float) -> str:
    return struct.pack("<d", d)[::-1].hex()


class Both:
    """The Python and the C supervisor, stepped together."""

    def __init__(self, host, own=1, peers=()):
        self.host, self.py = host, S.Supervisor(NEIGHBOURS, own, peers)
        mask = sum(1 << p for p in peers)
        self.lines, self.want = [f"sv_init 2 {own} {mask}"], [None]

    def step(self, x: S.Inputs, nb_slots):
        o = self.py.step(x)
        line = [f"sv_step {len(x.packets)}", *(p.hex() for p in x.packets), str(int(x.button_open)),
                str(int(x.voltage is not None)), _h(x.voltage if x.voltage is not None else 0.0)]
        for present, flag, finite in nb_slots:
            line += [str(int(present)), str(int(flag)), str(int(finite))]
        line += [str(int(x.motion_done)), str(x.damp), str(x.fault)]
        self.lines.append(" ".join(line))
        self.want.append(" ".join([str(o.state), str(o.reason), str(int(o.stop_flag)), *(_h(v) for v in o.velocity),
                                   str(o.last_seq), str(o.last_mode), str(int(o.mode_ignored)),
                                   str(self.py.discards), str(int(o.torque))]))
        return o

    def check(self):
        got = self.host(self.lines)
        for line, g, w in zip(self.lines, got, self.want):
            if w is not None:
                assert g == w, line


def _inputs(packets=(), button=False, voltage=None, nb=((True, False, True),) * 2, motion=False, damp=0, fault=0):
    neighbours = {n: (flag, [0.0] if finite else [float("nan")])
                  for n, (present, flag, finite) in zip(NEIGHBOURS, nb) if present}
    return S.Inputs(list(packets), button, voltage, neighbours, motion, damp, fault), nb


def test_constants_are_the_stop_logics():
    text = (ROOT / "firmware" / "leg-esp32" / "main" / "supervisor.h").read_text(encoding="utf-8")
    c = dict(re.findall(r"#define (SV_\w+) ([\d.]+)", text))
    assert int(c["SV_ALIVE_PERIODS"]) == stop_logic.ALIVE_TIMEOUT
    assert int(c["SV_NEIGHBOUR_TIMEOUT"]) == stop_logic.NEIGHBOUR_TIMEOUT
    assert int(c["SV_BUTTON_PERIODS"]) == stop_logic.BUTTON_PERIODS
    assert float(c["SV_LOW_VOLTAGE_V"]) == stop_logic.LOW_VOLTAGE
    assert int(c["SV_LOW_VOLTAGE_PERIODS"]) == stop_logic.LOW_VOLTAGE_PERIODS
    assert list(S.COMMAND_MAX) == list(env.COMMAND_MAX)
    src = (ROOT / "firmware" / "leg-esp32" / "main" / "supervisor.c").read_text(encoding="utf-8")
    assert "{0.23, 0.12, 0.8}" in src


def _random_run(rng, both: Both, periods=400):
    seq = int(rng.integers(0, 2**32))
    sent, seen = [], set()
    for k in range(periods):
        packets = []
        if rng.random() < 0.9:  # the PC's messages of this period
            for _ in range(int(rng.integers(1, 4))):
                u = rng.random()
                seq = (seq + 1) % 2**32
                if u < 0.02:
                    m = M.Message(M.STOP, seq=seq)
                elif u < 0.35:
                    mode = int(rng.choice([1, 2, 3, 4, 5, 6, 7, 0, 9], p=[.15, .2, .25, .08, .05, .02, .2, .025, .025]))
                    m = M.Message(M.MODE, seq=seq, mode=mode)
                elif u < 0.8:
                    v = tuple(M.f32(float(x)) for x in rng.uniform(-1.2, 1.2, 3))
                    m = M.Message(M.VELOCITY, seq=seq, velocity=v)
                else:
                    m = M.Message(M.ALIVE, seq=seq)
                sent.append(m)
                packets.append(M.encode(m))
        if sent and rng.random() < 0.15:  # a repeat or an older message
            old = sent[int(rng.integers(max(0, len(sent) - 20), len(sent)))]
            packets.insert(int(rng.integers(0, len(packets) + 1)), M.encode(old))
        if packets and rng.random() < 0.05:  # a corrupted copy
            b = bytearray(packets[0])
            b[int(rng.integers(0, len(b)))] ^= 1 << int(rng.integers(0, 8))
            packets.append(bytes(b))
        if rng.random() < 0.1:  # another leg's report (and this leg's own, which must change nothing), #246
            st = int(rng.choice([M.WALKING, M.STANDING, M.LYING, M.DAMPING, M.FAULT], p=[.4, .2, .2, .15, .05]))
            last = (seq - int(rng.integers(-3, 40))) % 2**32
            packets.append(M.encode(M.Message(M.LEG_STATE, sender=int(rng.integers(1, 5)),
                                              leg=M.LegState(st, 0, 0, last_seq=last))))
        if rng.random() < 0.03:  # another sender, and an unknown type
            packets.append(M.encode(M.Message(M.MODE, sender=16, seq=seq, mode=M.RESET)))
        if rng.random() < 0.02:
            body = M.encode(M.Message(M.ALIVE, seq=seq))[:-4]
            body = body[:5] + b"\x7f" + body[6:]
            packets.append(body + struct.pack("<I", __import__("zlib").crc32(body)))
        nb = tuple((rng.random() > 0.05, rng.random() < 0.002, rng.random() > 0.001) for _ in NEIGHBOURS)
        voltage = None if rng.random() < 0.1 else float(rng.choice([12.0, 11.1, 10.4, 10.5]))
        x, slots = _inputs(packets[:16], bool(rng.random() < 0.03), voltage, nb, bool(rng.random() < 0.2),
                           int(rng.choice([0, 6, 9], p=[0.996, 0.002, 0.002])),
                           int(rng.choice([0, 7, 8], p=[0.9996, 0.0002, 0.0002])))
        before = both.py.state
        stop_now = any(_is_stop(p) for p in x.packets)
        reset_now = any(_is_mode(p, M.RESET) for p in x.packets)
        o = both.step(x, slots)
        if stop_now and before not in (M.OFF, M.FAULT):
            assert o.state in (M.DAMPING, M.FAULT) and o.stop_flag
        if o.state != M.WALKING:
            assert o.velocity == (0.0, 0.0, 0.0)
        assert all(abs(v) <= c for v, c in zip(o.velocity, S.COMMAND_MAX))
        if before == M.DAMPING and o.state not in (M.DAMPING, M.FAULT):
            assert reset_now and o.state in (M.LYING, M.STANDING_UP)  # a "stand" may follow the reset
        if before == M.FAULT:
            assert o.state == M.FAULT
        assert o.torque == (o.state != M.OFF)
        if before == M.OFF and o.state != M.OFF:
            assert any(_is_mode(p, M.READY) for p in x.packets)
        seen.add(o.state)
    return seen


def _decoded(p):
    try:
        return M.decode(p)
    except M.MessageError:
        return None


def _is_stop(p):
    m = _decoded(p)
    return m is not None and m.sender == M.SENDER_PC and m.type == M.STOP


def _is_mode(p, mode):
    m = _decoded(p)
    return m is not None and m.sender == M.SENDER_PC and m.type == M.MODE and m.mode == mode


def test_c_equals_python_on_random_runs(host):
    rng = np.random.Generator(np.random.PCG64(232))
    states = set()
    for run in range(40):
        both = Both(host, peers=(2, 3, 4) if run % 2 else ())  # half with "stand" waiting for the other legs
        states |= _random_run(rng, both)
        both.check()
    assert states == set(range(8))  # every state was reached, so every check ran in it


def _seq():
    n = [0]

    def nxt():
        n[0] += 1
        return n[0]
    return nxt


def test_scripted_cases(host):
    both, seq = Both(host), _seq()

    def send(*msgs, **kw):
        x, slots = _inputs([M.encode(m) for m in msgs], **kw)
        return both.step(x, slots)

    def mode(m):
        return M.Message(M.MODE, seq=seq(), mode=m)

    assert send(M.Message(M.VELOCITY, seq=seq(), velocity=(0.1, 0.0, 0.0))).state == M.OFF
    assert send(mode(M.READY)).state == M.LYING
    assert send(mode(M.WALK)).mode_ignored  # not from lying
    assert send(mode(M.STAND)).state == M.STANDING_UP
    assert send(M.Message(M.ALIVE, seq=seq()), motion=True).state == M.STANDING
    o = send(M.Message(M.VELOCITY, seq=seq(), velocity=(M.f32(0.1), 0.0, 0.0)))
    assert o.velocity == (0.0, 0.0, 0.0)  # not walking: not used
    o = send(mode(M.WALK))
    assert o.state == M.WALKING and o.velocity == (0.0, 0.0, 0.0)
    v = M.Message(M.VELOCITY, seq=seq(), velocity=(M.f32(0.5), M.f32(-0.05), M.f32(0.3)))
    o = send(v)
    assert o.velocity == (0.23, float(M.f32(-0.05)), float(M.f32(0.3)))
    assert send(M.Message(M.VELOCITY, seq=v.seq, velocity=(0.0, 0.0, 0.0))).velocity == o.velocity  # a repeat
    old_stop = M.Message(M.STOP, seq=v.seq - 3)
    o = send(old_stop)
    assert o.state == M.DAMPING and o.reason == S.OPERATOR and o.stop_flag and o.velocity == (0.0, 0.0, 0.0)
    assert send(mode(M.WALK)).state == M.DAMPING
    o = send(mode(M.RESET), button=True)
    assert o.state == M.DAMPING and o.mode_ignored
    assert send(mode(M.RESET)).state == M.LYING
    for _ in range(stop_logic.ALIVE_TIMEOUT - 1):
        assert send().state == M.LYING
    o = send()
    assert o.state == M.DAMPING and o.reason == S.ALIVE_TIMEOUT
    both.check()


def test_seq_wraps(host):
    both = Both(host)

    def send(m):
        x, slots = _inputs([M.encode(m)])
        return both.step(x, slots)

    assert send(M.Message(M.MODE, seq=2**32 - 1, mode=M.READY)).state == M.LYING
    assert send(M.Message(M.MODE, seq=0, mode=M.STAND)).state == M.STANDING_UP  # 0 comes after 2^32 - 1
    o = send(M.Message(M.MODE, seq=2**32 - 2, mode=M.LIE_DOWN))  # older: ignored
    assert o.state == M.STANDING_UP and o.last_seq == 0
    both.check()


def test_tokens_are_not_alive(host):
    """Tokens from room devices (#232) never count as the PC's alive, and never reach the state machine."""
    both = Both(host)
    tok = M.Message(M.TOKENS, sender=33, room=M.Tokens(0, 1, 40, ((255, 255, 255, 255),)))
    x, slots = _inputs([M.encode(M.Message(M.MODE, seq=1, mode=M.READY))])
    assert both.step(x, slots).state == M.LYING
    for k in range(stop_logic.ALIVE_TIMEOUT):
        tok.seq = k
        x, slots = _inputs([M.encode(tok)])
        o = both.step(x, slots)
    assert o.state == M.DAMPING and o.reason == S.ALIVE_TIMEOUT and both.py.discards == 0


def test_off_holds_no_torque_whatever_arrives(host):
    """A leg in `off` keeps its servos' torque off and its velocity zero, whatever arrives: every message type from the
    PC and from others, in any order and with any seq, and every input condition; only an allowed "ready" leaves it
    (the coordinator's addition on #234)."""
    rng = np.random.Generator(np.random.PCG64(2340))
    both = Both(host)
    for k in range(300):
        packets = []
        for _ in range(int(rng.integers(0, 5))):
            t = int(rng.choice([M.ALIVE, M.STOP, M.MODE, M.VELOCITY, M.LEG_STATE, M.PAYLOAD_VALUES, M.TOKENS]))
            sender = 33 if t == M.TOKENS else int(rng.choice([0, 0, 0, 1, 16]))
            m = M.Message(t, sender=sender, seq=int(rng.integers(0, 2**32)))
            if t == M.MODE:
                m.mode = int(rng.choice([m_ for m_ in range(0, 10) if m_ != M.READY]))
            elif t == M.VELOCITY:
                m.velocity = tuple(M.f32(float(v)) for v in rng.uniform(-1, 1, 3))
            elif t == M.PAYLOAD_VALUES:
                m.payload = M.PayloadValues(1, (1.0,))
            elif t == M.TOKENS:
                m.room = M.Tokens(0, 1, 10, ((1, 2, 3, 4),))
            packets.append(M.encode(m))
        nb = tuple((bool(rng.random() < 0.5), bool(rng.random() < 0.5), bool(rng.random() < 0.5)) for _ in NEIGHBOURS)
        x, slots = _inputs(packets, bool(rng.random() < 0.5), float(rng.uniform(9, 13)), nb,
                           bool(rng.random() < 0.5), int(rng.choice([0, 6, 9])), int(rng.choice([0, 7, 8])))
        o = both.step(x, slots)
        assert o.state == M.OFF and not o.torque and o.velocity == (0.0, 0.0, 0.0) and not o.stop_flag
    # a "ready" refused by the stop logic (button open) leaves it off too
    x, slots = _inputs([M.encode(M.Message(M.MODE, seq=1, mode=M.READY))], button=True)
    o = both.step(x, slots)
    assert o.state == M.OFF and not o.torque and o.mode_ignored
    both.check()



class Legs:
    """Four supervisors exchanging leg_state every 5 periods, as the firmware does (#246)."""

    def __init__(self):
        self.sv = [S.Supervisor((), own_sender=i + 1, peers=tuple(p for p in range(1, 5) if p != i + 1))
                   for i in range(4)]
        self.k = 0
        self.reports: list[bytes] = []
        self.seq = 0

    def period(self, pc_packets, deaf=()):
        """pc_packets: the PC's packets of this period; `deaf` legs do not hear them."""
        outs = []
        for i, sv in enumerate(self.sv):
            packets = ([] if i in deaf else list(pc_packets)) + [r for r in self.reports]
            outs.append(sv.step(S.Inputs(packets)))
        self.reports = []
        self.k += 1
        if self.k % 5 == 0:
            for i, (sv, o) in enumerate(zip(self.sv, outs)):
                self.reports.append(M.encode(M.Message(M.LEG_STATE, sender=i + 1, seq=self.k,
                                                       leg=M.LegState(o.state, o.reason, last_seq=o.last_seq))))
        return outs


def _pc(seq, t, **kw):
    return M.encode(M.Message(t, seq=seq, **kw))


def test_a_stop_passes_from_leg_to_leg():
    legs, seq = Legs(), 0
    for mode in (M.READY,):
        seq += 1
        legs.period([_pc(seq, M.MODE, mode=mode)])
    for _ in range(10):
        seq += 1
        assert {o.state for o in legs.period([_pc(seq, M.ALIVE)])} == {M.LYING}
    seq += 1
    outs = legs.period([_pc(seq, M.STOP)], deaf={0})  # FL misses every copy of the stop
    assert [o.state for o in outs] == [M.LYING, M.DAMPING, M.DAMPING, M.DAMPING]
    for k in range(10):
        seq += 1
        outs = legs.period([_pc(seq, M.ALIVE)])
        if outs[0].state == M.DAMPING:
            break
    assert outs[0].state == M.DAMPING and outs[0].reason == S.NEIGHBOUR_STOP_FLAG
    assert k < 10  # within two telemetry intervals
    # a reset is not undone by the other legs' reports from before it
    seq += 1
    reset = seq
    assert {o.state for o in legs.period([_pc(seq, M.MODE, mode=M.RESET)])} == {M.LYING}
    stale = M.encode(M.Message(M.LEG_STATE, sender=2, leg=M.LegState(M.DAMPING, 1, last_seq=reset - 1)))
    seq += 1
    assert legs.sv[0].step(S.Inputs([_pc(seq, M.ALIVE), stale])).state == M.LYING
    for _ in range(12):
        seq += 1
        assert {o.state for o in legs.period([_pc(seq, M.ALIVE)])} == {M.LYING}
    # a fresh report of damping does pass on; a leg's own report and reports of other states do not
    fresh = M.encode(M.Message(M.LEG_STATE, sender=3, leg=M.LegState(M.DAMPING, 9, last_seq=seq)))
    own = M.encode(M.Message(M.LEG_STATE, sender=1, leg=M.LegState(M.DAMPING, 9, last_seq=seq)))
    walking = M.encode(M.Message(M.LEG_STATE, sender=2, leg=M.LegState(M.WALKING, 0, last_seq=seq)))
    seq += 1
    assert legs.sv[0].step(S.Inputs([_pc(seq, M.ALIVE), own, walking])).state == M.LYING
    seq += 1
    assert legs.sv[0].step(S.Inputs([_pc(seq, M.ALIVE), fresh])).state == M.DAMPING


def test_reset_of_all_legs_and_a_leg_in_fault():
    """The coordinator's two cases (2027-01-01): a reset given to all four legs at once succeeds although each still
    hears the others' last report of damping; a leg that stays in fault keeps the others from standing."""
    legs, seq = Legs(), 0
    seq += 1
    legs.period([_pc(seq, M.MODE, mode=M.READY)])
    seq += 1
    legs.period([_pc(seq, M.STOP)])
    for _ in range(12):  # everyone damping, and everyone's damping reports on the air
        seq += 1
        assert {o.state for o in legs.period([_pc(seq, M.ALIVE)])} == {M.DAMPING}
    assert legs.reports or legs.k % 5 != 0
    seq += 1
    stale = [M.encode(M.Message(M.LEG_STATE, sender=i + 1, leg=M.LegState(M.DAMPING, 1, last_seq=seq - 1)))
             for i in range(4)]
    legs.reports = stale  # the last reports from before the reset arrive in the reset's own period
    assert {o.state for o in legs.period([_pc(seq, M.MODE, mode=M.RESET)])} == {M.LYING}
    for _ in range(12):
        seq += 1
        assert {o.state for o in legs.period([_pc(seq, M.ALIVE)])} == {M.LYING}
    # HR goes to fault (its firmware found a servo not answering) and stays there
    fault_leg = legs.sv[3]
    seq += 1
    fault_leg.step(S.Inputs([_pc(seq, M.ALIVE)], fault=S.SERVO_NOT_ANSWERING))
    legs.reports = [M.encode(M.Message(M.LEG_STATE, sender=4, leg=M.LegState(M.FAULT, S.SERVO_NOT_ANSWERING,
                                                                            last_seq=seq)))]
    seq += 1
    outs = legs.period([_pc(seq, M.ALIVE)])
    assert [o.state for o in outs[:3]] == [M.DAMPING] * 3 and outs[3].state == M.FAULT
    # a reset: the three legs leave damping, but HR's next fault report (it acted on the reset's seq too) damps them
    for _ in range(3):
        seq += 1
        legs.period([_pc(seq, M.MODE, mode=M.RESET)])
        for _ in range(6):
            seq += 1
            outs = legs.period([_pc(seq, M.ALIVE)])
        assert [o.state for o in outs[:3]] == [M.DAMPING] * 3 and outs[3].state == M.FAULT
    # right after a reset, before HR's next report, "stand" is refused: HR has not been heard since the reset
    seq += 1
    legs.period([_pc(seq, M.MODE, mode=M.RESET)])
    seq += 1
    outs = legs.period([_pc(seq, M.MODE, mode=M.STAND)])
    assert all(o.state in (M.LYING, M.DAMPING) for o in outs[:3]) and all(o.mode_ignored or o.state == M.DAMPING
                                                                          for o in outs[:3])


def test_stand_waits_for_every_peer():
    legs, seq = Legs(), 0
    seq += 1
    legs.period([_pc(seq, M.MODE, mode=M.READY)])
    seq += 1
    outs = legs.period([_pc(seq, M.MODE, mode=M.STAND)])  # no reports yet: refused
    assert {o.state for o in outs} == {M.LYING} and all(o.mode_ignored for o in outs)
    for _ in range(6):
        seq += 1
        legs.period([_pc(seq, M.ALIVE)])
    seq += 1
    assert {o.state for o in legs.period([_pc(seq, M.MODE, mode=M.STAND)])} == {M.STANDING_UP}
