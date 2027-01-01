"""One leg board's supervisor: the command messages' receiver rules and the safety state machine (Issue #233;
docs/design/2026-12-23-command-and-telemetry-messages.md, "Rules for receivers"; docs/design/2026-12-02-safety-states.md,
"States"). The leg firmware's supervisor.c does the same operations (tests/test_supervisor.py, bit for bit).

Each control period the leg gives the supervisor the packets received from the PC in that period, its own readings
(the body button's loop, the lowest servo voltage), its neighbours' messages, and its own conditions (a motion
finished, a damp or fault condition found by the firmware: policy output, temperature, current, tilt, servo bus).
The supervisor returns the state, the velocity command for the policy, and the stop flag for the neighbours.

The stop conditions that involve messages are erg.stop_logic.LegStop, unchanged: the supervisor only feeds it.
What the supervisor adds, and cannot be bypassed by any message:
- a stop from the PC is acted on first in the period, in every state but `off`, whatever its seq (a stop is never
  discarded as "older", so a reordered or late copy still stops the leg);
- `damping` and `fault` take precedence over every mode; `damping` is left only by "reset" when LegStop allows it,
  and goes to `lying`; `fault` is left only by a power cycle;
- the velocity command reaches the policy only in `walking`, clipped to erg.env.COMMAND_MAX: a velocity message is
  used only while walking, and the command is zero on entering `walking` until a new velocity message arrives.

A stop is passed on from leg to leg (#246): a leg that hears another leg's leg_state report damping or fault damps
too (reason NEIGHBOUR_STOP_FLAG), unless the report is older than this leg's last reset (its last_seq, the PC's seq
the other leg had acted on, is before the reset's). This stands in for the stop flag in the neighbours' messages of
erg.stop_logic until the leg firmware has leg-to-leg messages; like a stop, it is not evaluated in `off`. And
"stand" waits for the other legs (`peers`): it is accepted only once every one of them has been heard since the last
reset (or ready) reporting neither damping nor fault, so a leg that stays in fault keeps the others lying.

Within a period: the stop first (with the other stop conditions), then the mode and velocity messages in the order
they arrived, then the end of a motion (of the one under way at the start of the period; a motion begun in the period does not end
in it).

In `off` the servos' torque is off (the `torque` output), whatever arrives: only a "ready" that the stop logic allows
leaves `off`. The stop logic does not run there: the servos hold nothing, and the alive timeout would
otherwise damp a leg that no PC has talked to yet. "ready" starts it afresh, and only if no stop condition holds.

Written with an AI assistant.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from erg import messages as M
from erg import stop_logic

COMMAND_MAX = (0.23, 0.12, 0.8)  # erg.env.COMMAND_MAX (checked in tests/test_supervisor.py)

# leg_state.reason codes (the messages record); NEIGHBOUR_STOP_FLAG is a new value (#233)
NONE, OPERATOR, BUTTON, ALIVE_TIMEOUT, NEIGHBOUR_MISSING, NEIGHBOUR_INVALID = 0, 1, 2, 3, 4, 5
POLICY_INVALID, SERVO_NOT_ANSWERING, BUS_ERRORS, TEMPERATURE, LOW_VOLTAGE, NEIGHBOUR_STOP_FLAG = 6, 7, 8, 9, 10, 11
SERVO_STALLED = 12  # erg.leg_guard (#242)


def reason_code(text: str) -> int:
    """erg.stop_logic.LegStop's reason, as a leg_state reason code."""
    if text == "operator":
        return OPERATOR
    if text == "button":
        return BUTTON
    if text == "alive timeout":
        return ALIVE_TIMEOUT
    if text == "low voltage":
        return LOW_VOLTAGE
    if text.startswith("no message"):
        return NEIGHBOUR_MISSING
    if text.startswith("invalid message"):
        return NEIGHBOUR_INVALID
    if text.startswith("stop flag"):
        return NEIGHBOUR_STOP_FLAG
    raise ValueError(text)


@dataclass
class Inputs:
    """One control period's inputs."""

    packets: list = field(default_factory=list)  # raw packets (bytes) received in the period, in arrival order
    button_open: bool = False
    voltage: float | None = None  # V, the lowest of the leg's servos; None: not read
    neighbours: dict = field(default_factory=dict)  # neighbour -> (stop flag, values), as stop_logic.Received
    motion_done: bool = False  # the stand-up or lie-down sequence has ended
    damp: int = NONE  # a damp condition the firmware found (a reason code), or NONE
    fault: int = NONE  # a fault condition (a reason code), or NONE


@dataclass
class Outputs:
    state: int
    reason: int
    stop_flag: bool  # sent to the neighbours (True in damping and fault)
    velocity: tuple  # (forward, sideways, turning) for the policy, doubles
    last_seq: int
    last_mode: int
    mode_ignored: bool
    torque: bool  # the servos' torque enabled: False in `off`, whatever arrives


def _newer(seq: int, last: int | None) -> bool:
    """seq comes after last by less than 2^31 (the counter wraps)."""
    return last is None or 0 < (seq - last) % 2**32 < 2**31


def _clip(v: float, m: float) -> float:
    return -m if v < -m else m if v > m else v


class Supervisor:
    def __init__(self, neighbours: tuple, own_sender: int = 0, peers: tuple = ()):
        """own_sender: this leg's sender number in leg_state (1-4), whose own reports are not a peer's. peers: the
        other legs' sender numbers whose reports "stand" waits for (all three on the robot, none on the bench)."""
        self.neighbours = neighbours
        self.own_sender = own_sender
        self.peers = tuple(peers)
        self.peer_ok: set = set()  # peers heard since the last reset (or ready) reporting neither damping nor fault
        self.reset_seq: int | None = None  # seq of the last reset acted on (#246)
        self.state = M.OFF
        self.reason = NONE
        self.stop = stop_logic.LegStop(neighbours)
        self.last_seq: int | None = None
        self.last_mode = 0
        self.mode_ignored = False
        self.velocity = (0.0, 0.0, 0.0)
        self.discards = 0
        self.shutdown = False

    def _damp(self, reason: int) -> None:
        if self.state not in (M.DAMPING, M.FAULT):
            self.state, self.reason = M.DAMPING, reason

    def step(self, x: Inputs) -> Outputs:
        stop, alive, actions, peer_stop = False, False, [], False
        moving = self.state  # a motion's end applies to the motion under way at the period's start
        for p in x.packets:
            try:
                m = M.decode(p)
            except M.MessageError as e:
                if e.code != M.UNKNOWN_TYPE:
                    self.discards += 1
                continue
            if m.type == M.LEG_STATE and 1 <= m.sender <= 4 and m.sender != self.own_sender:
                # another leg reports damping or fault: pass the stop on (#246), unless the report is older than
                # this leg's last reset (by the PC's seq the other leg had acted on)
                fresh = self.reset_seq is None or m.leg.last_seq == self.reset_seq or \
                    _newer(m.leg.last_seq, self.reset_seq)
                if m.leg.state in (M.DAMPING, M.FAULT) and fresh:
                    peer_stop = True
                    self.peer_ok.discard(m.sender)
                elif fresh:
                    self.peer_ok.add(m.sender)
                continue
            if m.sender != M.SENDER_PC:
                continue
            alive = True
            if m.type == M.STOP:  # rule 3: acted on whatever its seq
                stop = True
                if _newer(m.seq, self.last_seq):
                    self.last_seq = m.seq
                continue
            if not _newer(m.seq, self.last_seq):
                continue  # rule 2: a repeat or an older message
            self.last_seq = m.seq
            if m.type in (M.MODE, M.VELOCITY):
                actions.append(m)
        r = stop_logic.Received(operator_stop=stop, alive=alive, button_open=x.button_open, voltage=x.voltage,
                                neighbours=dict(x.neighbours))
        if self.state != M.OFF:
            if x.fault != NONE and self.state != M.FAULT:
                self.state, self.reason = M.FAULT, x.fault
            if self.stop.step(r):
                self._damp(reason_code(self.stop.reason))
            if x.damp != NONE:
                self._damp(x.damp)
            if peer_stop:
                self._damp(NEIGHBOUR_STOP_FLAG)
        for m in actions:  # after the stop, in arrival order
            if m.type == M.MODE:
                self._mode(m.mode, r, x, m.seq)
            elif self.state == M.WALKING:  # rule 5: used only while walking
                self.velocity = tuple(_clip(float(v), c) for v, c in zip(m.velocity, COMMAND_MAX))
        if self.state == moving == M.STANDING_UP and x.motion_done:
            self.state = M.STANDING
        elif self.state == moving == M.LYING_DOWN and x.motion_done:
            self.state = M.OFF if self.shutdown else M.LYING
        out_v = self.velocity if self.state == M.WALKING else (0.0, 0.0, 0.0)
        return Outputs(self.state, self.reason, self.state in (M.DAMPING, M.FAULT), out_v,
                       self.last_seq or 0, self.last_mode, self.mode_ignored, self.state != M.OFF)

    def _mode(self, mode: int, r: stop_logic.Received, x: Inputs, seq: int = 0) -> None:
        s, ok = self.state, True
        if s == M.FAULT:
            ok = False
        elif s == M.DAMPING:
            ok = mode == M.RESET and x.damp == NONE and self.stop.reset(r)
            if ok:
                self.state, self.reason, self.reset_seq = M.LYING, NONE, seq
                self.peer_ok = set()
        elif mode == M.READY and s == M.OFF:
            self.stop = stop_logic.LegStop(self.neighbours)
            if self.stop.reset(r) and x.damp == NONE:
                self.state, self.shutdown, self.peer_ok = M.LYING, False, set()
            else:
                ok = False
        elif mode == M.STAND and s == M.LYING and all(p in self.peer_ok for p in self.peers):
            self.state = M.STANDING_UP  # every other leg has reported since the reset, none stopping (#246)
        elif mode == M.WALK and s == M.STANDING:
            self.state, self.velocity = M.WALKING, (0.0, 0.0, 0.0)
        elif mode == M.STOP_WALKING and s == M.WALKING:
            self.state = M.STANDING
        elif mode in (M.LIE_DOWN, M.SHUTDOWN) and s in (M.STANDING, M.WALKING):
            self.state, self.shutdown = M.LYING_DOWN, mode == M.SHUTDOWN
        else:
            ok = False
        self.mode_ignored = not ok
        if ok:
            self.last_mode = mode
