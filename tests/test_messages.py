"""Command and telemetry messages, version 1 (Issue #229): erg/messages.py and the leg firmware's ergm.c.

Pass criteria:
- golden bytes: one message of every type encodes to the bytes written in
  docs/design/2026-12-23-command-and-telemetry-messages.md ("Golden bytes"), decodes back, and has the size of the
  record's table; every type fits one ESP-NOW packet (250 bytes);
- the C encoder gives the same bytes as Python, bit for bit, for 300 random messages of every type (random header
  fields, random f32 bit patterns for finite values, random integer fields over their whole ranges), and the C
  decoder reads those bytes back to the same fields;
- tokens (0x21, #232): oersted's fixed example bytes (its sim/message.py) are erg's; the values read back within half
  a step (1/510) of the numbers sent; a count outside 1-32 and a sender outside 32-63 are refused;
- refusals, in both: short, bad magic, bad version, wrong length for the type, bad CRC (every single-bit flip of a
  message), non-finite velocity and a payload_values count outside 1-32 give the same codes; an unknown type with a
  correct CRC is reported as unknown (ignored), not as a refusal;
- SLIP: packets containing END and ESC bytes round-trip in both; C and Python frame the same bytes; a byte stream
  with noise, empty frames, a bad escape and an overlong frame gives the same packets and the same drop count.

Written with an AI assistant.
"""

import struct
import zlib

import numpy as np
import pytest

from erg import messages as M

GOLDEN = {  # the record's "Golden bytes", CRC included
    "alive": (M.Message(M.ALIVE, seq=1, t_ms=1000), "4552474d0101000001000000e803000041dd5ac7"),
    "stop": (M.Message(M.STOP, flags=M.FLAG_REPEAT, seq=7, t_ms=1020), "4552474d0102000107000000fc0300004c66d750"),
    "mode": (M.Message(M.MODE, seq=2, t_ms=1040, mode=M.WALK), "4552474d0103000002000000100400000300000014596de6"),
    "velocity": (M.Message(M.VELOCITY, seq=3, t_ms=1060, velocity=(M.f32(0.1), 0.0, M.f32(-0.3))),
                 "4552474d010400000300000024040000cdcccc3d000000009a9999bedf99290d"),
    "leg_state": (M.Message(M.LEG_STATE, sender=1, seq=40, t_ms=2000,
                            leg=M.LegState(M.WALKING, 0, M.FOOT_CONTACT, (M.f32(0.05), M.f32(0.85), M.f32(-1.54)),
                                           (120, -340, 56), (31, 33, 35), 11870, 4210, 0, 3, M.WALK)),
                  "4552474d0110010028000000d007000004000100cdcc4c3d9a99593fb81ec5bf7800acfe38001f2123005e2e7210"
                  "000003000000030000000000000000006b0e51fa"),
    "payload_values": (M.Message(M.PAYLOAD_VALUES, sender=16, seq=9, t_ms=2010,
                                 payload=M.PayloadValues(1, (M.f32(0.25), M.f32(-1.5)))),
                       "4552474d0120100009000000da070000020100000000803e0000c0bf" + "00" * 120 + "00443956"),
    # oersted's fixed example (physical-edge-native/oersted, sim/message.py and tests/test_message.py, PR #5)
    "tokens": (M.Message(M.TOKENS, sender=33, seq=7, t_ms=1234,
                         room=M.Tokens(5, 2, 80, (M.token_bytes([1.0, 0.5, 0.0, 1.0]),
                                                  M.token_bytes([0.25, 0.3333, 0.75, 0.1111])))),
               "4552474d0121210007000000d2040000020502005000" + "0000" + "ff8000ff4055bf1c" + "00" * 120 + "ffd830c6"),
}


def test_golden_bytes_and_sizes():
    assert zlib.crc32(b"123456789") == 0xCBF43926  # the IEEE CRC-32's check value
    for name, (m, golden) in GOLDEN.items():
        b = M.encode(m)
        assert b.hex() == golden, name
        assert M.decode(b) == m
    sizes = {M.ALIVE: 20, M.STOP: 20, M.MODE: 24, M.VELOCITY: 32, M.LEG_STATE: 66, M.PAYLOAD_VALUES: 152,
             M.TOKENS: 156}
    for t, n in sizes.items():
        assert M.HEADER + M.PAYLOAD_SIZE[t] + M.CRC == n <= M.MAX_SIZE


def _f32_bits(rng, n):
    """Random finite f32 values (random bit patterns, NaN and infinity redrawn)."""
    out = []
    while len(out) < n:
        u = int(rng.integers(0, 2**32))
        f = struct.unpack("<f", struct.pack("<I", u))[0]
        if np.isfinite(f):
            out.append(f)
    return out


def _fbits(f):
    return struct.pack("<f", f)[::-1].hex()


def _random_message(rng, t):
    m = M.Message(t, int(rng.integers(0, 256)), int(rng.integers(0, 256)), int(rng.integers(0, 2**32)),
                  int(rng.integers(0, 2**32)))
    if t == M.MODE:
        m.mode = int(rng.integers(0, 256))
    elif t == M.VELOCITY:
        m.velocity = tuple(_f32_bits(rng, 3))
    elif t == M.LEG_STATE:
        m.leg = M.LegState(*(int(x) for x in rng.integers(0, 256, 3)), tuple(_f32_bits(rng, 3)),
                           tuple(int(x) for x in rng.integers(-2**15, 2**15, 3)),
                           tuple(int(x) for x in rng.integers(0, 256, 3)),
                           *(int(x) for x in rng.integers(0, 2**16, 3)), int(rng.integers(0, 2**32)),
                           int(rng.integers(0, 256)), *(int(x) for x in rng.integers(-2**15, 2**15, 3)))
    elif t == M.PAYLOAD_VALUES:
        n = int(rng.integers(1, 33))
        m.payload = M.PayloadValues(int(rng.integers(0, 256)), tuple(_f32_bits(rng, n)))
    elif t == M.TOKENS:
        m.sender = int(rng.integers(32, 64))
        n = int(rng.integers(1, 33))
        m.room = M.Tokens(int(rng.integers(0, 256)), int(rng.integers(0, 2**16)), int(rng.integers(0, 2**16)),
                          tuple(tuple(int(b) for b in rng.integers(0, 256, 4)) for _ in range(n)))
    return m


def _fields(m):
    """The text of the host program's ergm_enc arguments and ergm_dec output after the rc."""
    f = [m.type, m.sender, m.flags, m.seq, m.t_ms]
    if m.type == M.MODE:
        f.append(m.mode)
    elif m.type == M.VELOCITY:
        f += [_fbits(v) for v in m.velocity]
    elif m.type == M.LEG_STATE:
        s = m.leg
        f += [s.state, s.reason, s.flags, *(_fbits(v) for v in s.joints), *s.load, *s.temperature, s.voltage_mv,
              s.loop_max_us, s.bus_errors, s.last_seq, s.last_mode, s.forward_mm_s, s.sideways_mm_s, s.yaw_mrad_s]
    elif m.type == M.PAYLOAD_VALUES:
        f += [len(m.payload.values), m.payload.payload_id, *(_fbits(v) for v in m.payload.values)]
    elif m.type == M.TOKENS:
        t = m.room
        f += [len(t.tokens), t.first, t.table, t.age_ms, *(b for tok in t.tokens for b in tok)]
    return [str(x) for x in f]


def test_c_codec_equals_python(host):
    rng = np.random.Generator(np.random.PCG64(229))
    msgs = [_random_message(rng, t) for t in M.PAYLOAD_SIZE for _ in range(300)]
    enc = host([f"ergm_enc {' '.join(_fields(m))}" for m in msgs])
    want = [M.encode(m) for m in msgs]
    assert enc == [b.hex() for b in want]
    dec = host([f"ergm_dec {b.hex()}" for b in want])
    for m, line in zip(msgs, dec):
        assert line.split() == ["0", *_fields(m)]
        assert M.decode(bytes.fromhex(M.encode(m).hex())) == m


def _code(data):
    try:
        M.decode(data)
        return M.OK
    except M.MessageError as e:
        return e.code


def test_refusals_are_the_same(host):
    good = M.encode(M.Message(M.VELOCITY, seq=5, velocity=(0.1, 0.0, 0.2)))
    cases = [good[:19], b"ERGX" + good[4:], good[:4] + b"\x02" + good[5:], good + b"\x00", good[:-5] + good[-4:]]
    cases += [bytes(b ^ (1 << k) if i == j else b for i, b in enumerate(good))
              for j in range(len(good)) for k in range(8)]

    def resealed(body):
        return body + struct.pack("<I", zlib.crc32(body))

    nan = resealed(good[:16] + struct.pack("<3f", 0.1, float("nan"), 0.0))
    inf = resealed(good[:16] + struct.pack("<3f", float("inf"), 0.0, 0.0))
    pv = M.encode(M.Message(M.PAYLOAD_VALUES, sender=16, payload=M.PayloadValues(3, (1.0, 2.0))))
    pv0 = resealed(pv[:16] + b"\x00" + pv[17:-4])
    pv33 = resealed(pv[:16] + b"\x21" + pv[17:-4])
    unknown = resealed(good[:5] + b"\x7f" + good[6:-4])
    tk = M.encode(M.Message(M.TOKENS, sender=40, room=M.Tokens(0, 1, 50, ((1, 2, 3, 4),))))
    tk0 = resealed(tk[:16] + b"\x00" + tk[17:-4])
    tk33 = resealed(tk[:16] + b"\x21" + tk[17:-4])
    tk_pc = resealed(tk[:6] + b"\x00" + tk[7:-4])  # tokens must come from a room device
    cases += [nan, inf, pv0, pv33, tk0, tk33, tk_pc, unknown]
    got = [int(line.split()[0]) for line in host([f"ergm_dec {c.hex()}" for c in cases])]
    assert got == [_code(c) for c in cases]
    assert got[:5] == [M.SHORT, M.BAD_MAGIC, M.BAD_VERSION, M.BAD_LENGTH, M.BAD_LENGTH]
    assert all(g != M.OK for g in got[5:-8])  # no single-bit flip passes
    assert got[-8:] == [M.BAD_FIELD] * 7 + [M.UNKNOWN_TYPE]


def test_slip(host):
    packets = [bytes([0xC0, 0xDB, 0x01, 0xDB, 0xDC, 0xC0]), M.encode(M.Message(M.STOP, seq=0xC0DB))]
    rng = np.random.Generator(np.random.PCG64(1055))
    packets += [bytes(rng.integers(0, 256, int(n)).astype(np.uint8)) for n in rng.integers(1, 250, 20)]
    for p in packets:
        framed = M.slip_encode(p)
        assert host([f"slip_enc {p.hex()}"])[0] == framed.hex()
        assert M.SlipDecoder().feed_all(framed) == [p]
    stream = (b"\x05\x06" + M.slip_encode(packets[0]) + b"\xc0\xc0" + b"\xdb\x01\xc0" + bytes(300) + b"\xc0"
              + M.slip_encode(packets[1]) + M.slip_encode(packets[2])[:10])
    d = M.SlipDecoder()
    want = d.feed_all(stream)
    line = host([f"slip_dec {stream.hex()}"])[0].split()
    assert line[:-2] == [p.hex() for p in want] and line[-2:] == ["dropped", str(d.dropped)]
    # noise before the first END is delivered as a frame of its own; the bad escape and the overlong frame drop
    assert want == [b"\x05\x06", packets[0], packets[1]] and d.dropped == 2


def test_token_values_within_half_a_step():
    values = [[1.0, 0.5, 0.0, 1.0], [0.25, 0.3333, 0.75, 0.1111], [-0.2, 1.4, 0.002, 0.998]]
    m = M.decode(M.encode(M.Message(M.TOKENS, sender=63, room=M.Tokens(0, 9, M.AGE_UNKNOWN,
                                                                        tuple(M.token_bytes(v) for v in values)))))
    assert m.room.age_ms == 65535 and m.room.table == 9
    for sent, got in zip(values, m.room.values()):
        for a, b in zip(sent, got):
            assert abs(min(max(a, 0.0), 1.0) - b) <= 0.5 / 255 + 1e-12



def test_rate_fields(host):
    """#250: the mean rates in leg_state's formerly reserved bytes: rounding half away from zero and saturation, the
    same in C; zero fields with the flags clear decode as before (the golden bytes are unchanged)."""
    rng = np.random.Generator(np.random.PCG64(250))
    means = [*rng.uniform(-0.5, 0.5, 300), 0.0, -0.0, 0.0005, -0.0005, 0.0015, 40.0, -40.0, 32.7675, -32.7675]
    lines = []
    for v in means:
        lines.append(f"ratefield {struct.pack('<d', v)[::-1].hex()} {struct.pack('<d', 1000.0)[::-1].hex()}")
    assert [int(g) for g in host(lines)] == [M.rate_field(v) for v in means]
    assert M.rate_field(0.0005) == 1 and M.rate_field(-0.0005) == -1 and M.rate_field(40.0) == 32767
    m = M.Message(M.LEG_STATE, sender=2, leg=M.LegState(M.WALKING, flags=M.VELOCITY_VALID | M.YAW_VALID,
                                                        forward_mm_s=148, sideways_mm_s=-3, yaw_mrad_s=-251))
    b = M.encode(m)
    assert b[16 + 40:16 + 46] == struct.pack("<3h", 148, -3, -251) and M.decode(b) == m
