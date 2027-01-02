# Messages for commands and telemetry, version 1

Date: 2026-12-23. Issue: #194. Planned in the record of #190
([build, train and develop](2026-12-19-build-train-develop.md)) as the first part of the SDK, the toolkit for
developers. This record was written by an AI assistant (Claude Code) from the command path of
[2026-12-03-stop-button-and-command-path.md](2026-12-03-stop-button-and-command-path.md), the
[safety states](2026-12-02-safety-states.md) and `erg/stop_logic.py`.

**Status:** the codec (encoding, decoding, CRC-32 and SLIP framing) is implemented in Python (`erg/messages.py`) and
in the leg firmware's C (`firmware/leg-esp32/main/ergm.c`), bit for bit against each other (Issue #229,
`tests/test_messages.py`). It was brought forward from after 2027-02-21 for the demo of that date, at the
coordinator's request of 2027-01-01. The receivers' rules, the bridge board and the PC client follow, each in its own
issue.

## Scope

These messages carry what the operator sends to the robot and what the robot reports back:
- the PC's command server sends: alive, stop, the mode changes, the velocity command;
- each leg board sends its telemetry;
- a head payload sends extra values for the policy.

The path:

```
PC (command server) ──USB serial──► bridge board ──ESP-NOW broadcast──► 4 leg boards (and a head)
PC ◄──USB serial── bridge board ◄──ESP-NOW── leg boards (telemetry), head (payload values)
```

ESP-NOW is the ESP32's direct radio link, without a Wi-Fi router.

**The messages between the legs are not part of this spec.** They stay in Dyne's wire format (`dyne-wire`, version 2;
pena-meta `contracts.md`), checked bit for bit against the simulation. The messages here are erg's own:
- they use their own magic and version;
- they are **not** carried inside Dyne's radio envelope, whose payload must be Dyne's own messages.

A change to Dyne's format would go to pena-meta first. This spec needs none.

## Layout (little-endian)

Every message is one ESP-NOW packet, at most **250 bytes** (ESP-NOW's limit for one packet), and the same bytes on the
USB serial link.

```text
offset size field
0      4    magic    = "ERGM" (0x45 0x52 0x47 0x4D)
4      1    version  = 1
5      1    type     (below)
6      1    sender   0 = the PC's command server; 1-4 = leg boards FL, FR, HL, HR (erg/robot.py order + 1);
                     16-31 = head payloads; 32-63 = room devices (from 2027-01-01, #232); others reserved
7      1    flags    bit 0: repeat (a copy of a message already sent, same seq); other bits 0
8      4    seq      u32, per sender: +1 for each new message; a repeat keeps it
12     4    t_ms     u32, the sender's clock in milliseconds (wraps; for logs and delay measurements only)
16     N    payload  (depends on type; N is fixed per type)
16+N   4    crc32    IEEE CRC-32 (the same as zlib's) over bytes 0 .. 16+N−1
```

On the USB serial link, each message is framed with SLIP (RFC 1055), so the bridge can find the message boundaries
in the byte stream. Real numbers are IEEE single precision (f32). The firmware turns a received command into the
policy's double-precision input in one fixed way: `(double)value`.

## Types

| Type | Name | From → to | Payload | Bytes in all |
|---|---|---|---|---|
| 0x01 | `alive` | PC → legs | none | 20 |
| 0x02 | `stop` | PC → legs | none | 20 |
| 0x03 | `mode` | PC → legs | u8 mode, 3 reserved bytes | 24 |
| 0x04 | `velocity` | PC → legs | f32 forward (m/s), f32 sideways (m/s), f32 turning (rad/s) | 32 |
| 0x10 | `leg_state` | leg → PC | see below | 66 |
| 0x20 | `payload_values` | head → legs, PC | u8 count (1-32), u8 payload id, 2 reserved bytes, then 32 × f32 (unused ones 0) | 152 |
| 0x21 | `tokens` (added 2027-01-01, #232) | room device → PC (and legs) | see below | 156 |

**`mode` values**:

| Value | Mode | Meaning in the [safety states](2026-12-02-safety-states.md) |
|---|---|---|
| 1 | `ready` | `off` → `lying` |
| 2 | `stand` | `lying` → `standing up` |
| 3 | `walk` | `standing` → `walking` |
| 4 | `stop_walking` | `walking` → `standing` |
| 5 | `lie_down` | `standing` or `walking` → `lying down` |
| 6 | `shutdown` | `lying down`, then off |
| 7 | `reset` | leave `damping` if every condition allows it (`erg/stop_logic.py`, `reset`) |

A mode that does not apply in the present state is ignored (and reported in `leg_state`).

**`leg_state` payload** (46 bytes), sent by each leg every 5 control periods (0.1 s):

```text
offset size field
0      1    state          0 off, 1 lying, 2 standing up, 3 standing, 4 walking, 5 lying down, 6 damping, 7 fault
1      1    reason         why damping or fault was entered: 0 none, 1 operator stop, 2 button loop, 3 alive timeout,
                           4 neighbour missing, 5 neighbour invalid, 6 policy output invalid, 7 servo not answering,
                           8 bus errors, 9 temperature, 10 low voltage, 11 a neighbour's stop flag (added
                           2027-01-01, #233), 12 a servo stalled (#242); others reserved
2      1    flags          bit 0: foot contact; bit 1: the last mode was ignored; bit 2: the velocity estimates at
                           40-43 are valid; bit 3: the yaw rate at 44 is valid (bits 2-3 from #250); other bits 0
3      1    reserved       0
4      12   joints         3 × f32, joint angles (rad): abduction, hip flexion, knee
16     6    load           3 × i16, the servos' load readings (their own units, −1000 .. 1000)
22     3    temperature    3 × u8, °C
25     1    reserved       0
26     2    voltage        u16, the servo supply in mV (the lowest of the three servos)
28     2    loop_max_us    u16, the longest control loop in the last 0.1 s (µs; 65535 if longer)
30     2    bus_errors     u16, bus errors since start (wraps)
32     4    last_seq       u32, the seq of the last command from the PC acted on
36     4    last_mode      u8 the last mode acted on, then 3 reserved bytes
40     2    forward_mm_s   i16, the base controller's forward velocity estimate, mm/s (#250)
42     2    sideways_mm_s  i16, its sideways velocity estimate, mm/s (#250)
44     2    yaw_mrad_s     i16, the gyroscope's yaw rate less its offset measured while standing, mrad/s (#250)
```

**Rates in `leg_state`** (added 2027-01-01, #250; asked by the demo for the PC's position estimate). Offsets
40-45 were reserved (0), so a meaning was given to them without a new `version`:
- Each is the **mean over the 0.1 s since the leg's previous `leg_state`**, not the value at that moment, because
  the velocity swings within a step. Rounded half away from zero, saturated to ±32767 (`erg.messages.rate_field`,
  `ergm_rate_field`).
- **"Not estimated" is a clear flag bit**, not the value: with bit 2 clear, the velocity fields are 0 and mean "not
  estimated" (the leg was not walking for the whole interval); with bit 3 clear, the yaw rate is 0 and means "not
  estimated" (no IMU, or less than 1 s of standing so far to measure the gyroscope's offset).
- The yaw offset is measured while standing, over up to 10 s, and taken off on the board. The PC sums the rates of
  the legs it hears and integrates them; a lost packet loses 0.1 s of data and no counter wraps.
- The yaw axis is the board's z after its mounting (`s_mount` in the firmware), which is to be set when the board's
  place on the torso is fixed.

**`payload_values`** is the head payload interface of the record of #190: a payload board joins the broadcast and
sends up to 32 values. Which values enter the policy, and in which order, is fixed by the policy package (its
observation spec), identified by `payload id`. A policy without payload observations ignores the message.

## Golden bytes

One message of every type, in hex, CRC included. `tests/test_messages.py` checks them in Python, and checks the C
codec against Python. f32 values are the single-precision roundings of the numbers shown.

| Message | Bytes |
|---|---|
| `alive`, seq 1, t_ms 1000 | `4552474d0101000001000000e803000041dd5ac7` |
| `stop`, repeat flag, seq 7, t_ms 1020 | `4552474d0102000107000000fc0300004c66d750` |
| `mode` walk, seq 2, t_ms 1040 | `4552474d0103000002000000100400000300000014596de6` |
| `velocity` (0.1, 0, −0.3), seq 3, t_ms 1060 | `4552474d010400000300000024040000cdcccc3d000000009a9999bedf99290d` |
| `leg_state` from FL, seq 40, t_ms 2000: walking, contact, joints (0.05, 0.85, −1.54), load (120, −340, 56), 31/33/35 °C, 11870 mV, loop 4210 µs, 0 bus errors, last command seq 3, last mode walk | `4552474d0110010028000000d007000004000100cdcc4c3d9a99593fb81ec5bf7800acfe38001f2123005e2e7210000003000000030000000000000000006b0e51fa` |
| `payload_values` from head 16, seq 9, t_ms 2010: id 1, values (0.25, −1.5) | `4552474d0120100009000000da070000020100000000803e0000c0bf`, then 120 zero bytes, then `00443956` |
| `tokens` from room device 33, seq 7, t_ms 1234: first 5, table 2, age 80 ms, tokens (1, 0.5, 0, 1) and (0.25, 0.3333, 0.75, 0.1111) | `4552474d0121210007000000d20400000205020050000000ff8000ff4055bf1c`, then 120 zero bytes, then `ffd830c6` |

**`tokens`** (added 2027-01-01, #232; proposed by the demo of 2027-02-21, physical-edge-native/oersted
`docs/design/2027-01-01-demo.md`, section 4). A room device sends what it sees of the floor, four numbers per patch,
5 to 10 times a second. Payload (136 bytes):

```text
offset size field
0      1    count     tokens in this message, 1-32
1      1    first     place of the first one in the device's list of patches (a device with more than 32 sends two)
2      2    table     u16, revision of the table "device -> list of patches" that sender and receiver both hold
4      2    age_ms    u16, age of the newest sensor frame behind these tokens when sent; 65535 if that old or older
6      2    reserved  0
8      128  tokens    32 x (c0, c1, c2, seen), one byte each, unused ones 0; a value is byte / 255
```

The sender is a room device (32-63); `count` outside 1-32 or another sender is refused (a bad field). Senders round a
number v in [0, 1] to `int(v * 255 + 0.5)`; receivers read `byte / 255.0` in double precision, the same bits
everywhere. The meaning of the four numbers, and what to do when tokens are late or missing, are the demo's
(oersted's record above); erg owns only the layout. The fixed example of oersted's `sim/message.py` is erg's golden
bytes for this type (below).

Rules for `tokens`, in addition to the rules below (checked by erg as the owner of the format, 2027-01-01):
- **Tokens are never `alive`**, and never commands: only the PC (sender 0) is alive, and only its messages change a
  leg's state or velocity (`erg/supervisor.py`, `tests/test_supervisor.py`).
- **A receiver drops tokens whose `table` is not its own**, and counts them apart from discards.
- **Age**: `age_ms` is the age when sent. The senders' clocks are not shared, so a receiver adds the time since it
  received the message, by its own clock, and never uses `t_ms` across senders.
- **Where they go, first stage**: to the PC, through the bridge board's USB link. The PC turns them into a `velocity`
  command and sends it as sender 0, so the legs keep one source of commands and their firmware needs no change for
  tokens. The leg boards receive the broadcast too and ignore it, since only the PC's messages act on a leg. Tokens enter the legs' policy only in a later stage, with a policy trained to use them.
- **Airtime**: tokens share the radio channel with the legs' messages to their neighbours (four legs at 50 Hz). A leg
  damps after 5 missing neighbour messages in a row, so the load must not make those messages collide often. Six
  devices at 5 Hz (4.7 kB/s) is the starting rate; 10 Hz only after the share of lost neighbour messages has been
  measured with the devices sending (`hands-on`, #232).

## Rules for receivers

1. Discard a packet whose magic, version, length for its type or CRC-32 is wrong, without acting on it. Count the
   discards (telemetry may report them later).
2. Act on each message **once** per sender and `seq`; a repeat (same `seq`) is not acted on again. A `seq` older than
   the last acted on is ignored, where "older" means behind by less than 2³¹ (so the counter may wrap).
3. **`stop` is acted on in every state**, and before any other message in the same period. The server sends it three
   times, 20 ms apart, with the same `seq` (flag bit 0 set on the copies).
4. **`alive`**: if none arrives from the PC for 0.3 s (15 control periods; `erg/stop_logic.py`, `ALIVE_TIMEOUT`), the
   leg damps. Any valid message from the PC (sender 0) counts as alive.
5. **`velocity`**: the leg clips each part to the command range (`erg/env.py`, `COMMAND_MAX`: 0.23 m/s, 0.12 m/s,
   0.8 rad/s). It uses the command only while walking. The server ramps velocity commands (#157); the legs do not.
6. Unknown types are ignored. This is what lets later versions add types without breaking older boards.

### How the leg applies the rules (Issue #233)

`erg/supervisor.py` and the leg firmware's `supervisor.c` apply the rules above, bit for bit against each other
(`tests/test_supervisor.py`). They feed `erg/stop_logic.py`'s stop conditions unchanged, and run the safety states of
the safety-states record. The implementation had to decide these points:

- **A `stop` is acted on whatever its `seq`.** A stop is never discarded as "older" under rule 2. A stop overtaken by
  a later message, or a late copy, still stops the leg. Acting on a stop twice changes nothing, since damping is
  latched.
- **Order within a period:** the stop and the other stop conditions first; then the `mode` and `velocity` messages
  in the order they arrived; then the end of a motion. A motion ends only if it was under way at the start of the
  period, so "stand" and the end of standing up cannot fall in the same period.
- **Velocity:** a `velocity` message is used only while walking (rule 5). On entering walking the command is zero
  until a new `velocity` message arrives, so an old command never starts the robot moving.
- **In `off`** the servos' torque stays off whatever arrives (the supervisor's `torque` output; the coordinator's
  addition of 2027-01-01, tested over every message type and input), and the stop conditions are not evaluated: the servos hold nothing, and the
  alive timeout would otherwise damp a leg that no PC has talked to yet. "ready" starts them afresh, and is refused
  unless the stop logic's reset conditions hold (alive, button closed, voltage, neighbours present and not stopping).
- The two points above on `off` and on "reset" were confirmed by the coordinating agent on 2027-01-01.
- **"reset"** leaves damping only if the stop logic's reset conditions hold and the firmware reports no damp
  condition in that period. It goes to `lying`. A "stand" later in the same period is a separate command, and may
  follow.
- **`fault`** is entered on a fault condition reported by the firmware (servo not answering, bus errors), and left
  only by a power cycle.
- **A stop passes from leg to leg through `leg_state`** (#246), until the legs exchange their own messages in Dyne's
  wire format. A leg that hears another leg's `leg_state` (sender 1-4, not itself) report damping or fault damps too,
  with reason 11. A report whose `last_seq` is before the seq of this leg's last accepted reset is ignored, so the
  other legs' stale reports cannot re-damp a leg just reset. As with a stop, nothing changes in `off`. With
  `leg_state` at 10 Hz, a leg that missed every copy of the PC's stop damps within about 0.1-0.2 s. A reset given to
  all legs at once succeeds, although each still hears the others' last damping reports (they are older than the
  reset). **"stand" waits for the other legs**: it is accepted only once each of them has been heard since the last
  reset (or ready) reporting neither damping nor fault. So a leg that stays in fault keeps the others lying, and the
  operator waits about 0.1 s after a reset before "stand". A single leg on the bench sets `CONFIG_ERG_SOLO_LEG` and
  does not wait.
- **Reason 11**, a neighbour's stop flag, is a new value in the `reason` field. Before, it had no code. This does not
  change `version` (see below).

## Versions

- A new message type, or a meaning given to a reserved field whose old value 0 keeps the old meaning, does not change
  `version`. The new type is listed here with the date it was added.
- Any other change raises `version`. Examples: a new layout, a changed unit, a changed field, a changed rule.
- A board accepts only the versions it was built for. Telemetry reports the version in a later type if needed.
- The spec is erg's own. If another repository comes to use it, it is listed in pena-meta `contracts.md` through a
  proposal there.

## Checks planned with the implementations (after 2027-02-21)

- **Byte layouts:** golden byte strings for every type, checked in Python and in C, for the client library and the
  firmware.
- **Receiver rules 1–6:** tested on the host, with Dyne's virtual network giving loss and repeats.
- **On the boards (`hands-on`):** the time from a press on the phone to damping (target under 100 ms, from the
  command-path record), and how many packets are lost.

## Other options considered

- **Carry these messages inside Dyne's envelope** (it already has a sequence number and a CRC-32). Not taken: its
  payload is defined as Dyne's own messages. Using it for erg's commands would bend a contract that dyne owns.
- **JSON text messages**, as in Dyne's control plane over MQTT. Easier to read, but larger. `leg_state` would not fit
  250 bytes comfortably, and parsing costs time on the leg boards inside the 20 ms loop.
- **Double precision for commands.** Not needed: the command is an operator's input, and its conversion to double
  on the board is fixed, so the policy's input is still the same bits on every board.
