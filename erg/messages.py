"""Command and telemetry messages, version 1 (Issue #229; docs/design/2026-12-23-command-and-telemetry-messages.md).

The PC's command server sends alive, stop, mode and velocity messages; each leg board sends leg_state; a head payload
sends payload_values. Every message is one ESP-NOW packet of at most 250 bytes, and the same bytes on the USB serial
link, where SLIP (RFC 1055) frames them. The leg firmware's C codec (firmware/leg-esp32/main/ergm.c) gives the same
bytes (tests/test_messages.py).

Layout (little-endian): magic "ERGM", u8 version, u8 type, u8 sender, u8 flags, u32 seq, u32 t_ms, the payload
(fixed length per type), u32 IEEE CRC-32 (zlib's) over everything before it. Real numbers are IEEE single precision.

Written with an AI assistant.
"""

from __future__ import annotations

import math
import struct
import zlib
from dataclasses import dataclass, field

MAGIC = b"ERGM"
VERSION = 1
HEADER = 16
CRC = 4
MAX_SIZE = 250  # one ESP-NOW packet

ALIVE, STOP, MODE, VELOCITY, LEG_STATE, PAYLOAD_VALUES, TOKENS = 0x01, 0x02, 0x03, 0x04, 0x10, 0x20, 0x21
PAYLOAD_SIZE = {ALIVE: 0, STOP: 0, MODE: 4, VELOCITY: 12, LEG_STATE: 46, PAYLOAD_VALUES: 132, TOKENS: 136}
NAMES = {ALIVE: "alive", STOP: "stop", MODE: "mode", VELOCITY: "velocity", LEG_STATE: "leg_state",
         PAYLOAD_VALUES: "payload_values", TOKENS: "tokens"}

SENDER_PC = 0  # 1-4: leg boards FL, FR, HL, HR (erg/robot.py order + 1); 16-31: head payloads; 32-63: room devices
ROOM_SENDERS = range(32, 64)  # tokens (#232)
MAX_TOKENS = 32
AGE_UNKNOWN = 65535  # tokens.age_ms: this old or older
FLAG_REPEAT = 0x01

# mode values
READY, STAND, WALK, STOP_WALKING, LIE_DOWN, SHUTDOWN, RESET = range(1, 8)
MODES = range(1, 8)
# leg_state.state
OFF, LYING, STANDING_UP, STANDING, WALKING, LYING_DOWN, DAMPING, FAULT = range(8)
# leg_state.flags
FOOT_CONTACT, MODE_IGNORED, VELOCITY_VALID, YAW_VALID = 0x01, 0x02, 0x04, 0x08  # 0x04, 0x08: #250
MAX_PAYLOAD_VALUES = 32

# why decode refused a packet (receiver rule 1); UNKNOWN_TYPE is not a refusal: the packet is ignored (rule 6)
OK, SHORT, BAD_MAGIC, BAD_VERSION, BAD_LENGTH, BAD_CRC, BAD_FIELD, UNKNOWN_TYPE = 0, -1, -2, -3, -4, -5, -6, 1


class MessageError(ValueError):
    def __init__(self, code: int, text: str):
        super().__init__(text)
        self.code = code


@dataclass
class LegState:
    state: int = OFF
    reason: int = 0
    flags: int = 0
    joints: tuple = (0.0, 0.0, 0.0)  # rad, as f32
    load: tuple = (0, 0, 0)  # i16
    temperature: tuple = (0, 0, 0)  # u8, C
    voltage_mv: int = 0
    loop_max_us: int = 0
    bus_errors: int = 0
    last_seq: int = 0
    last_mode: int = 0
    # #250: means over the 0.1 s since the previous leg_state; 0 when their flag bit is clear ("not estimated")
    forward_mm_s: int = 0  # i16, the base controller's velocity estimate (VELOCITY_VALID)
    sideways_mm_s: int = 0  # i16 (VELOCITY_VALID)
    yaw_mrad_s: int = 0  # i16, the gyroscope's yaw rate less its offset measured while standing (YAW_VALID)


@dataclass
class PayloadValues:
    payload_id: int = 0
    values: tuple = ()  # 1-32 values, as f32


@dataclass
class Tokens:
    """tokens (0x21, #232): up to 32 patches of the floor, four bytes each (c0, c1, c2, seen; value = byte / 255)."""

    first: int = 0  # place of the first token in the device's list of patches
    table: int = 0  # u16, revision of the table "device -> list of patches"
    age_ms: int = 0  # u16, age of the newest sensor frame behind the tokens when sent; AGE_UNKNOWN if older
    tokens: tuple = ()  # 1-32 tuples of four bytes (0-255)

    def values(self) -> list[list[float]]:
        return [[b / 255 for b in t] for t in self.tokens]


def token_bytes(values) -> tuple:
    """Four numbers in [0, 1] (clipped) to the four bytes sent, rounded half up: int(v * 255 + 0.5)."""
    return tuple(int(min(max(float(v), 0.0), 1.0) * 255 + 0.5) for v in values)


@dataclass
class Message:
    type: int
    sender: int = SENDER_PC
    flags: int = 0
    seq: int = 0
    t_ms: int = 0
    mode: int = 0  # MODE
    velocity: tuple = (0.0, 0.0, 0.0)  # VELOCITY: forward (m/s), sideways (m/s), turning (rad/s), as f32
    leg: LegState = field(default_factory=LegState)  # LEG_STATE
    payload: PayloadValues = field(default_factory=PayloadValues)  # PAYLOAD_VALUES
    room: Tokens = field(default_factory=Tokens)  # TOKENS


def f32(x: float) -> float:
    """x rounded to single precision, as the message carries it."""
    return struct.unpack("<f", struct.pack("<f", x))[0]


def _payload(m: Message) -> bytes:
    if m.type in (ALIVE, STOP):
        return b""
    if m.type == MODE:
        return struct.pack("<B3x", m.mode)
    if m.type == VELOCITY:
        return struct.pack("<3f", *m.velocity)
    if m.type == LEG_STATE:
        s = m.leg
        return struct.pack("<BBBx3f3h3BxHHHIB3x3h", s.state, s.reason, s.flags, *s.joints, *s.load,
                           *s.temperature, s.voltage_mv, s.loop_max_us, s.bus_errors, s.last_seq, s.last_mode,
                           s.forward_mm_s, s.sideways_mm_s, s.yaw_mrad_s)
    if m.type == PAYLOAD_VALUES:
        v = list(m.payload.values)
        if not 1 <= len(v) <= MAX_PAYLOAD_VALUES:
            raise MessageError(BAD_FIELD, "payload_values needs 1-32 values")
        return struct.pack("<BB2x32f", len(v), m.payload.payload_id, *(v + [0.0] * (MAX_PAYLOAD_VALUES - len(v))))
    if m.type == TOKENS:
        t = m.room
        if not 1 <= len(t.tokens) <= MAX_TOKENS or m.sender not in ROOM_SENDERS:
            raise MessageError(BAD_FIELD, "tokens needs 1-32 tokens from a room device (sender 32-63)")
        body = bytes(b for tok in t.tokens for b in tok)
        return struct.pack("<BBHH2x", len(t.tokens), t.first, t.table, t.age_ms) + body.ljust(4 * MAX_TOKENS, b"\0")
    raise MessageError(UNKNOWN_TYPE, f"unknown type {m.type}")


def encode(m: Message) -> bytes:
    body = struct.pack("<4sBBBBII", MAGIC, VERSION, m.type, m.sender, m.flags, m.seq, m.t_ms) + _payload(m)
    return body + struct.pack("<I", zlib.crc32(body))


def decode(data: bytes) -> Message:
    """The message in `data` (one packet), or MessageError with the code of the refusal. An unknown type with a
    correct CRC raises MessageError(UNKNOWN_TYPE): receivers ignore it without counting it as a discard."""
    if len(data) < HEADER + CRC:
        raise MessageError(SHORT, "shorter than a header and CRC")
    magic, version, mtype, sender, flags, seq, t_ms = struct.unpack_from("<4sBBBBII", data)
    if magic != MAGIC:
        raise MessageError(BAD_MAGIC, "bad magic")
    if version != VERSION:
        raise MessageError(BAD_VERSION, f"version {version}")
    n = PAYLOAD_SIZE.get(mtype)
    if n is not None and len(data) != HEADER + n + CRC:
        raise MessageError(BAD_LENGTH, f"{NAMES[mtype]}: {len(data)} bytes")
    if struct.unpack_from("<I", data, len(data) - CRC)[0] != zlib.crc32(data[:-CRC]):
        raise MessageError(BAD_CRC, "bad CRC-32")
    if n is None:
        raise MessageError(UNKNOWN_TYPE, f"unknown type {mtype}")
    m = Message(mtype, sender, flags, seq, t_ms)
    p = data[HEADER:HEADER + n]
    if mtype == MODE:
        m.mode = p[0]
    elif mtype == VELOCITY:
        m.velocity = struct.unpack("<3f", p)
        if not all(math.isfinite(v) for v in m.velocity):
            raise MessageError(BAD_FIELD, "velocity not finite")
    elif mtype == LEG_STATE:
        u = struct.unpack("<BBBx3f3h3BxHHHIB3x3h", p)
        m.leg = LegState(u[0], u[1], u[2], u[3:6], u[6:9], u[9:12], u[12], u[13], u[14], u[15], u[16], u[17], u[18],
                         u[19])
    elif mtype == PAYLOAD_VALUES:
        count, pid = p[0], p[1]
        if not 1 <= count <= MAX_PAYLOAD_VALUES:
            raise MessageError(BAD_FIELD, f"payload_values count {count}")
        m.payload = PayloadValues(pid, struct.unpack_from(f"<{count}f", p, 4))
    elif mtype == TOKENS:
        count, first, table, age = struct.unpack_from("<BBHH", p)
        if not 1 <= count <= MAX_TOKENS or sender not in ROOM_SENDERS:
            raise MessageError(BAD_FIELD, f"tokens: count {count}, sender {sender}")
        m.room = Tokens(first, table, age, tuple(tuple(p[8 + 4 * k:12 + 4 * k]) for k in range(count)))
    return m


# --- SLIP framing (RFC 1055) on the USB serial link ---

END, ESC, ESC_END, ESC_ESC = 0xC0, 0xDB, 0xDC, 0xDD


def slip_encode(packet: bytes) -> bytes:
    """END, the packet with END and ESC escaped, END (the leading END flushes noise on the line)."""
    out = bytearray([END])
    for b in packet:
        out += bytes([ESC, ESC_END]) if b == END else bytes([ESC, ESC_ESC]) if b == ESC else bytes([b])
    out.append(END)
    return bytes(out)


class SlipDecoder:
    """Byte-at-a-time SLIP decoder, as the firmware's: feed(byte) returns a packet when an END closes a non-empty
    frame. A frame longer than MAX_SIZE, or with ESC followed by anything but ESC_END or ESC_ESC, is dropped up to
    the next END (and counted in `dropped`)."""

    def __init__(self):
        self.buf = bytearray()
        self.esc = False
        self.bad = False
        self.dropped = 0

    def feed(self, b: int) -> bytes | None:
        if b == END:
            frame, bad = bytes(self.buf), self.bad
            self.buf.clear()
            self.esc = self.bad = False
            if bad:
                self.dropped += 1
                return None
            return frame or None
        if self.bad:
            return None
        if self.esc:
            self.esc = False
            if b not in (ESC_END, ESC_ESC):
                self.bad = True
                return None
            b = END if b == ESC_END else ESC
        elif b == ESC:
            self.esc = True
            return None
        if len(self.buf) >= MAX_SIZE:
            self.bad = True
            return None
        self.buf.append(b)
        return None

    def feed_all(self, data: bytes) -> list[bytes]:
        return [p for p in (self.feed(b) for b in data) if p is not None]


def rate_field(mean: float, scale: float = 1000.0) -> int:
    """A mean rate (m/s or rad/s) as the i16 field (mm/s or mrad/s): rounded half away from zero, saturated to
    +-32767 (#250). The firmware's ergm_rate_field gives the same."""
    v = mean * scale
    r = int(v + 0.5) if v >= 0 else -int(-v + 0.5)
    return max(-32767, min(32767, r))
