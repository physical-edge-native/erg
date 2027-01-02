"""The PC's command server for the legs (Issue #244): alive, stop, mode and velocity messages (erg.messages), sent
through the bridge board (firmware/bridge-esp32c6) or a simulated link. scripts/command_client.py puts a keyboard
window on it.

What keeps the robot safe is that the legs stop on their own when the PC goes quiet (erg.supervisor: the alive
timeout of 0.3 s damps them). The server therefore never sends alive unless an operator is in control, and on any loss
of control it sends a stop and then goes silent:
- the stop key;
- the window losing the keyboard focus;
- quitting the program, or the program ending in any way (`close`, also from `with` blocks);
- the serial link to the bridge failing (the write raises): nothing can be sent, and the legs time out.
Resuming after a stop takes an operator's "reset" (damping -> lying), then "stand" and "walk" again.

Timing (the messages record):
- alive every ALIVE_PERIOD;
- the velocity command every VELOCITY_PERIOD, ramped at RAMP_SECONDS from zero to COMMAND_MAX (as #157);
- stop sent 3 times, 20 ms apart, with one seq;
- a mode sent twice, 20 ms apart, with one seq.

Written with an AI assistant; tested against erg.supervisor through a simulated link, not yet run with the boards.
"""

from __future__ import annotations

from erg import messages as M

COMMAND_MAX = (0.23, 0.12, 0.8)  # erg.env.COMMAND_MAX: forward, sideways (m/s), turning (rad/s)
ALIVE_PERIOD = 0.05  # s: six alive messages within the legs' 0.3 s timeout
VELOCITY_PERIOD = 0.1  # s
RAMP_SECONDS = 2.0  # from zero to COMMAND_MAX (#157: the command rises over 2 s)
REPEAT_GAP = 0.02  # s between copies of a stop or a mode
STOP_COPIES = 3
MODE_COPIES = 2


class CommandServer:
    def __init__(self, send):
        """send(packet bytes) hands one message to the link; an exception there counts as a lost link."""
        self._send = send
        self.seq = 0
        self.t = 0.0
        self.active = False  # an operator is in control: alive and velocity are sent
        self.silent = False  # control was lost: nothing more is sent until `take_control`
        self.target = (0.0, 0.0, 0.0)
        self.command = (0.0, 0.0, 0.0)
        self._next_alive = 0.0
        self._next_velocity = 0.0
        self._pending: list[tuple[float, bytes]] = []  # (time, packet) copies to send
        self.log: list[str] = []
        self.lost_reason = ""

    def _next_seq(self) -> int:
        self.seq = (self.seq + 1) % 2**32
        return self.seq

    def _emit(self, packet: bytes) -> None:
        if self.silent:
            return
        try:
            self._send(packet)
        except Exception as e:  # the link failed: the legs will time out
            self.silent, self.active = True, False
            self.lost_reason = f"link: {e}"
            self.log.append(self.lost_reason)

    def _message(self, m: M.Message, copies: int = 1) -> None:
        m.seq = self._next_seq()
        m.t_ms = int(self.t * 1000) % 2**32
        self._emit(M.encode(m))
        for k in range(1, copies):
            m.flags = M.FLAG_REPEAT
            self._pending.append((self.t + k * REPEAT_GAP, M.encode(m)))

    # --- the operator's actions ---

    def take_control(self) -> None:
        """Start (or resume after a loss of control): alive and velocity are sent again; the velocity is zero."""
        self.silent, self.active, self.lost_reason = False, True, ""
        self.target = self.command = (0.0, 0.0, 0.0)
        self._next_alive = self._next_velocity = self.t

    def mode(self, mode: int) -> None:
        if self.active:
            if mode != M.WALK:
                self.target = self.command = (0.0, 0.0, 0.0)
            self._message(M.Message(M.MODE, mode=mode), MODE_COPIES)

    def set_target(self, forward: float, sideways: float, turning: float) -> None:
        self.target = tuple(max(-c, min(c, float(v))) for v, c in zip((forward, sideways, turning), COMMAND_MAX))

    def stop(self, reason: str = "stop key") -> None:
        """Stop: the legs damp. Alive goes on (the operator is still in control), so that "reset" can follow."""
        self.target = self.command = (0.0, 0.0, 0.0)
        self._pending = [p for p in self._pending if M.decode(p[1]).type == M.STOP]
        self._message(M.Message(M.STOP), STOP_COPIES)
        self.log.append(f"stop: {reason}")

    def lose_control(self, reason: str) -> None:
        """Focus lost, quitting: stop, send its copies, then nothing more (the legs' alive timeout stays behind)."""
        if self.silent:
            return
        self.stop(reason)
        for _, p in sorted(self._pending):
            self._emit(p)  # the copies at once: there may be no later tick
        self._pending = []
        self.silent, self.active, self.lost_reason = True, False, reason

    def close(self) -> None:
        self.lose_control("program closed")

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False

    # --- time ---

    def tick(self, t: float) -> None:
        """Advance to time t (s); call every 10 ms or more often."""
        dt = max(0.0, t - self.t)
        self.t = t
        due = [p for p in self._pending if p[0] <= t]
        self._pending = [p for p in self._pending if p[0] > t]
        for _, p in sorted(due):
            self._emit(p)
        if not self.active or self.silent:
            return
        step = [c * dt / RAMP_SECONDS for c in COMMAND_MAX]
        self.command = tuple(c + max(-s, min(s, g - c)) for c, g, s in zip(self.command, self.target, step))
        if t >= self._next_velocity:
            self._message(M.Message(M.VELOCITY, velocity=tuple(M.f32(v) for v in self.command)))
            self._next_velocity = max(self._next_velocity + VELOCITY_PERIOD, t + VELOCITY_PERIOD / 2)
            self._next_alive = t + ALIVE_PERIOD  # any message counts as alive
        elif t >= self._next_alive:
            self._message(M.Message(M.ALIVE))
            self._next_alive = t + ALIVE_PERIOD


KEY_MODES = {"r": M.READY, "s": M.STAND, "w": M.WALK, "x": M.STOP_WALKING, "l": M.LIE_DOWN, "e": M.RESET}
KEY_STEPS = {"Up": ("forward", 0.05), "Down": ("forward", -0.05), "Left": ("turning", 0.2),
             "Right": ("turning", -0.2), "a": ("sideways", 0.04), "d": ("sideways", -0.04)}


def handle_key(server: CommandServer, keysym: str, target: dict, foot_stop: bool) -> str:
    """One key press in the client's window. With `foot_stop` (a second USB keyboard on the floor, for an operator
    whose hands are busy), **every key is a stop**; the modes are then given with the window's buttons. Otherwise
    SPACE stops, Enter takes control, r s w x l e give modes, the arrows and a, d change the target, 0 zeroes it and
    q quits. Returns what was done ("stop", "quit", "control", "mode", "target", or "")."""
    if foot_stop or keysym == "space":
        server.stop("foot key" if foot_stop else "stop key")
        return "stop"
    if keysym == "q":
        return "quit"
    if keysym == "Return":
        server.take_control()
        return "control"
    if keysym in KEY_MODES:
        server.mode(KEY_MODES[keysym])
        return "mode"
    if keysym == "0":
        target.update(forward=0.0, sideways=0.0, turning=0.0)
    elif keysym in KEY_STEPS:
        name, step = KEY_STEPS[keysym]
        target[name] += step
    else:
        return ""
    server.set_target(target["forward"], target["sideways"], target["turning"])
    return "target"


class SerialLink:
    """The bridge board's USB serial port: SLIP frames out, and the legs' packets (leg_state) in."""

    def __init__(self, port: str, baud: int = 115200):
        import serial  # pyserial: uv sync --extra bench

        self.port = serial.Serial(port, baud, timeout=0)
        self.rx = M.SlipDecoder()

    def send(self, packet: bytes) -> None:
        self.port.write(M.slip_encode(packet))

    def receive(self) -> list[bytes]:
        return self.rx.feed_all(self.port.read(4096))

    def close(self) -> None:
        self.port.close()
