"""The PC's command server (Issue #244) and its speed input from a local program (Issue #258), against the legs' supervisor (erg.supervisor) through a simulated link.

Pass criteria, with four legs' supervisors stepped every control period (20 ms) on what the link delivered in it, and
the server ticked every 10 ms:
- the start-up chain: take control, ready, stand (the stand-up ends after 50 periods), walk; then the legs' velocity
  follows the operator's target, ramped at COMMAND_MAX per 2 s and clipped to COMMAND_MAX;
- every way of losing control damps all four legs within the stated time of the event:
  - the stop key: in the next control period;
  - lost keyboard focus and closing the program: in the next control period;
  - the link going silent (every packet dropped) or failing (the send raises): within the alive timeout (15 periods)
    plus one period;
- after a stop, "reset" brings the legs back to lying only (never walking);
- a stop whose first copy is lost still damps (the copies carry it);
- the server sends nothing after a loss of control, and no alive is sent before `take_control`;
- speed input (#258), with simulated datagrams: followed while armed and cut to the film's limits; zero velocity
  when older than 0.3 s and a stop after 1.0 s of silence; a key stop is not undone by later speeds, only the
  operator's reset re-arms; a velocity key wins; malformed, non-finite, repeated or older datagrams count as none;
  speed from before arming is never used; it is held at zero until all four legs report walking, so "walk" starts
  from zero with the ramp; the status reply;
- framing: every packet the server sends is a valid version-1 message, and SLIP-framed packets come back unchanged.

Written with an AI assistant.
"""

import numpy as np

from erg import command_client as C
from erg import messages as M
from erg import supervisor as S

PERIOD = 0.02
STAND_UP_PERIODS = 50


class Robot:
    """Four legs' supervisors behind a link; `drop(packet)` decides which packets are lost."""

    def __init__(self, drop=lambda p: False):
        self.legs = [S.Supervisor(()) for _ in range(4)]
        self.k = [0] * 4  # periods in the present state, as the firmware counts them
        self.inbox: list[bytes] = []
        self.sent: list[bytes] = []
        self.drop = drop
        self.out = [None] * 4

    def send(self, packet: bytes) -> None:
        self.sent.append(packet)
        if not self.drop(packet):
            self.inbox.append(packet)

    def period(self):
        packets, self.inbox = self.inbox, []
        for i, sv in enumerate(self.legs):
            before = sv.state
            done = (sv.state == M.STANDING_UP and self.k[i] >= STAND_UP_PERIODS) or \
                   (sv.state == M.LYING_DOWN and self.k[i] >= STAND_UP_PERIODS)
            self.out[i] = sv.step(S.Inputs(list(packets), motion_done=done))
            self.k[i] = self.k[i] + 1 if self.out[i].state == before else 0
        return self.out

    def states(self):
        return {o.state for o in self.out}


def run(server, robot, seconds, t0, on_period=None):
    """Tick the server every 10 ms and the legs every 20 ms from t0 for `seconds`; returns the end time."""
    t = t0
    for n in range(round(seconds / 0.01)):
        t = t0 + (n + 1) * 0.01
        server.tick(t)
        if n % 2 == 1:
            robot.period()
            if on_period:
                on_period(t)
    return t


def walking(drop=lambda p: False):
    robot = Robot(drop)
    server = C.CommandServer(robot.send)
    t = run(server, robot, 0.2, 0.0)
    assert not robot.sent  # nothing before an operator takes control
    server.take_control()
    t = run(server, robot, 0.1, t)
    server.mode(M.READY)
    t = run(server, robot, 0.1, t)
    assert robot.states() == {M.LYING}
    server.mode(M.STAND)
    t = run(server, robot, (STAND_UP_PERIODS + 5) * PERIOD, t)
    assert robot.states() == {M.STANDING}
    server.mode(M.WALK)
    t = run(server, robot, 0.1, t)
    assert robot.states() == {M.WALKING}
    return server, robot, t


def test_start_up_and_velocity():
    server, robot, t = walking()
    server.set_target(0.5, -0.05, 0.3)  # forward beyond COMMAND_MAX: clipped
    seen = []
    t = run(server, robot, 3.0, t, lambda _: seen.append(robot.out[0].velocity))
    assert robot.states() == {M.WALKING}
    v = np.array(seen)
    assert np.all(np.diff(v[:, 0]) >= -1e-9)  # rising
    assert np.max(np.diff(v[:, 0])) <= 1.15 * C.COMMAND_MAX[0] / C.RAMP_SECONDS * C.VELOCITY_PERIOD  # ramped (ticks of 10 ms)
    assert abs(v[-1, 0] - 0.23) < 1e-6 and abs(v[-1, 1] + 0.05) < 1e-6 and abs(v[-1, 2] - 0.3) < 1e-6
    for p in robot.sent:
        M.decode(p)  # every packet is a valid message


def _damped_within(server_event, periods):
    server, robot, t = walking()
    server.set_target(0.15, 0.0, 0.0)
    t = run(server, robot, 1.0, t)
    server_event(server)
    states = []
    run(server, robot, (periods + 20) * PERIOD, t, lambda _: states.append(robot.states()))
    first = next(i for i, s in enumerate(states) if s == {M.DAMPING})
    assert first < periods, first
    assert all(s == {M.DAMPING} for s in states[first:])
    return server, robot


def test_stop_key():
    server, robot = _damped_within(lambda s: s.stop(), 1)
    assert all(o.velocity == (0.0, 0.0, 0.0) for o in robot.out)
    server.mode(M.RESET)
    run(server, robot, 0.2, server.t)
    assert robot.states() == {M.LYING}  # reset goes to lying, never walking


def test_lost_focus_and_closing():
    for event in (lambda s: s.lose_control("focus lost"), lambda s: s.close()):
        server, robot = _damped_within(event, 1)
        n = len(robot.sent)
        run(server, robot, 1.0, server.t)
        assert len(robot.sent) == n and server.silent  # nothing after a loss of control


def test_context_manager_stops_on_exit():
    robot = Robot()
    with C.CommandServer(robot.send) as server:
        server.take_control()
        server.tick(0.05)
    assert M.decode(robot.sent[-1]).type == M.STOP and server.silent


def test_silent_or_failing_link():
    silent = {"on": False}
    server, robot, t = walking(drop=lambda p: silent["on"])
    silent["on"] = True
    states = []
    run(server, robot, 0.5, t, lambda _: states.append(robot.states()))
    first = next(i for i, s in enumerate(states) if s == {M.DAMPING})
    assert first <= 15  # the alive timeout

    def failing(packet):
        raise OSError("USB unplugged")

    server2, robot2, t2 = walking()
    server2._send = failing
    states = []
    run(server2, robot2, 0.5, t2, lambda _: states.append(robot2.states()))
    assert server2.silent and "USB" in server2.lost_reason
    assert next(i for i, s in enumerate(states) if s == {M.DAMPING}) <= 15


def test_stop_with_its_first_copy_lost():
    lost = {"first": True}

    def drop(p):
        if M.decode(p).type == M.STOP and lost["first"]:
            lost["first"] = False
            return True
        return False

    server, robot, t = walking(drop)
    server.stop()
    run(server, robot, 0.1, t)
    assert robot.states() == {M.DAMPING}


def test_slip_round_trip():
    server = C.CommandServer(lambda p: None)
    packets = []
    server._send = packets.append
    server.take_control()
    server.mode(M.READY)
    server.stop()
    for t in np.arange(0.01, 0.5, 0.01):
        server.tick(float(t))
    stream = b"".join(M.slip_encode(p) for p in packets)
    assert M.SlipDecoder().feed_all(stream) == packets


def test_script_help():
    import subprocess
    import sys
    from pathlib import Path

    script = Path(__file__).resolve().parent.parent / "scripts" / "command_client.py"
    r = subprocess.run([sys.executable, str(script), "--help"], capture_output=True, text=True)
    assert r.returncode == 0 and "--sim" in r.stdout and "--speed-port" in r.stdout


def test_foot_stop_every_key_stops():
    """A second keyboard on the floor (the coordinator's and DEMO's filming plan): with foot_stop, every key,
    simulated as a key event, damps the walking legs in the next period; without it only SPACE does."""
    for keysym in ("space", "a", "Return", "q", "F5", "Up", "KP_Enter"):
        server, robot, t = walking()
        target = {"forward": 0.1, "sideways": 0.0, "turning": 0.0}
        assert C.handle_key(server, keysym, target, foot_stop=True) == "stop"
        run(server, robot, 0.04, t)
        assert robot.states() == {M.DAMPING}, keysym
    server, robot, t = walking()
    target = {"forward": 0.0, "sideways": 0.0, "turning": 0.0}
    assert C.handle_key(server, "Up", target, foot_stop=False) == "target" and server.target[0] == 0.05
    assert C.handle_key(server, "space", target, foot_stop=False) == "stop"
    run(server, robot, 0.04, t)
    assert robot.states() == {M.DAMPING}


# --- speed from a local program (Issue #258) ---

def _dgram(seq, vx, vy=0.0, wz=0.0):
    import json

    return json.dumps({"seq": seq, "vx": vx, "vy": vy, "wz": wz}).encode()


def _walking_with_speed():
    server, robot, t = walking()
    speed = C.SpeedInput(server)
    return server, robot, speed, t


def _run_speed(server, robot, speed, seconds, t0, send=None):
    """Tick everything every 10 ms; send(t, n) may return a datagram to deliver in that tick."""
    t, seen = t0, []
    for n in range(round(seconds / 0.01)):
        t = t0 + (n + 1) * 0.01
        if send:
            d = send(t, n)
            if d is not None:
                speed.receive(d, t)
        legs = {i + 1: o for i, o in enumerate(robot.out) if o is not None}
        speed.tick(t, legs)
        server.tick(t)
        if n % 2 == 1:
            robot.period()
            seen.append((robot.states(), robot.out[0].velocity))
    return t, seen


def test_speed_is_followed_within_the_film_limits():
    server, robot, speed, t = _walking_with_speed()
    t, seen = _run_speed(server, robot, speed, 3.0, t,
                         lambda t, n: _dgram(n // 10, 0.3, -0.2, 0.5) if n % 10 == 0 else None)
    assert seen[-1][0] == {M.WALKING}
    v = seen[-1][1]
    assert abs(v[0] - 0.10) < 1e-6 and abs(v[1] + 0.05) < 1e-6 and abs(v[2] - 0.3) < 1e-6  # cut to the limits
    st = speed.status({1: robot.out[0]})
    assert st["armed"] and st["legs"][0] == "walking" and abs(st["sent"][0] - 0.10) < 1e-4


def test_stale_speed_gives_zero_then_a_stop():
    server, robot, speed, t = _walking_with_speed()
    t, _ = _run_speed(server, robot, speed, 2.0, t, lambda t, n: _dgram(n, 0.08) if n % 10 == 0 else None)
    t_last = t
    t, seen = _run_speed(server, robot, speed, 1.5, t)  # the program falls silent
    zero_at = next(i for i, (_, v) in enumerate(seen) if server.target == (0.0, 0.0, 0.0))
    assert zero_at * 0.02 <= 0.4
    assert seen[-1][0] == {M.DAMPING} and server.last_stop == "speed source silent"
    assert not server.external_armed


def test_a_key_stop_is_not_undone_by_later_speed():
    server, robot, speed, t = _walking_with_speed()
    t, _ = _run_speed(server, robot, speed, 1.0, t, lambda t, n: _dgram(n, 0.08) if n % 10 == 0 else None)
    assert C.handle_key(server, "space", {"forward": 0, "sideways": 0, "turning": 0}, False) == "stop"
    t, seen = _run_speed(server, robot, speed, 1.0, t, lambda t, n: _dgram(1000 + n, 0.08) if n % 10 == 0 else None)
    assert seen[-1][0] == {M.DAMPING} and not server.external_armed and server.target == (0.0, 0.0, 0.0)
    # only the operator's reset re-arms; then ready again, stand, walk, and the fresh speed is followed
    server.mode(M.RESET)
    t = run(server, robot, 0.1, t)
    server.mode(M.STAND)
    t = run(server, robot, (STAND_UP_PERIODS + 5) * PERIOD, t)
    server.mode(M.WALK)
    t, seen = _run_speed(server, robot, speed, 2.0, t, lambda t, n: _dgram(5000 + n, 0.06) if n % 10 == 0 else None)
    assert seen[-1][0] == {M.WALKING} and abs(seen[-1][1][0] - 0.06) < 1e-3


def test_a_velocity_key_wins_and_bad_datagrams_count_as_none():
    server, robot, speed, t = _walking_with_speed()
    target = {"forward": 0.0, "sideways": 0.0, "turning": 0.0}
    C.handle_key(server, "Up", target, False)
    t, _ = _run_speed(server, robot, speed, 1.0, t, lambda t, n: _dgram(n, 0.09) if n % 10 == 0 else None)
    assert not server.external_armed and server.target[0] == 0.05  # the key's target, not the program's
    s2 = C.SpeedInput(C.CommandServer(lambda p: None))
    for bad in (b"not json", b'{"seq": 1, "vx": "x", "vy": 0, "wz": 0}', b'{"seq": 1, "vx": NaN, "vy": 0, "wz": 0}',
                b'{"seq": 1, "vx": 0.1}', b"\xff\xfe", b"[1, 2]"):
        assert not s2.receive(bad, 0.0)
    assert s2.receive(_dgram(5, 0.05), 0.0) and not s2.receive(_dgram(5, 0.05), 0.0)  # a repeat
    assert not s2.receive(_dgram(4, 0.05), 0.0) and s2.receive(_dgram(6, 0.05), 0.0)


def test_no_speed_before_data_after_arming():
    """Arming waits for fresh data: speed received before the operator armed is never used, and no stop is made
    while no data has flowed since arming."""
    robot = Robot()
    server = C.CommandServer(robot.send)
    speed = C.SpeedInput(server)
    speed.receive(_dgram(1, 0.1), 0.0)  # before take_control
    server.take_control()
    for n in range(300):
        tt = 0.01 * (n + 1)
        speed.tick(tt)
        server.tick(tt)
    assert server.target == (0.0, 0.0, 0.0) and server.external_armed and not server.last_stop



def test_speed_waits_until_all_legs_walk():
    """DEMO's request (2027-01-02): after reset or take control, the program's speed is held at zero until all four
    legs report walking, so that "walk" starts from zero with the ramp."""
    robot = Robot()
    server = C.CommandServer(robot.send)
    speed = C.SpeedInput(server)
    server.take_control()
    t = 0.0
    feed = lambda t, n: _dgram(n, 0.1) if n % 10 == 0 else None  # noqa: E731
    server.mode(M.READY)
    t, _ = _run_speed(server, robot, speed, 0.2, t, feed)
    server.mode(M.STAND)
    t, seen = _run_speed(server, robot, speed, (STAND_UP_PERIODS + 5) * PERIOD, t, lambda t, n: feed(t, n + 100))
    assert server.command == (0.0, 0.0, 0.0) and robot.states() == {M.STANDING}
    server.mode(M.WALK)
    t, seen = _run_speed(server, robot, speed, 3.0, t, lambda t, n: feed(t, n + 1000))
    v = [s[1][0] for s in seen]
    assert v[0] == 0.0 and abs(v[-1] - 0.1) < 1e-6
    assert max(b - a for a, b in zip(v, v[1:])) <= 1.15 * C.COMMAND_MAX[0] / C.RAMP_SECONDS * C.VELOCITY_PERIOD


# --- erg's heading in the status (Issue #262) ---

def _yaw_state(mrad_s, valid=True):
    return M.LegState(state=M.WALKING, flags=M.YAW_VALID if valid else 0, yaw_mrad_s=mrad_s)


def _run_heading(h, seconds, t0, states, period=0.01, report=0.1):
    """The client's loop every `period`; each leg in `states` (leg -> LegState or None) reports every `report`."""
    t, next_report = t0, t0
    while t < t0 + seconds - 1e-9:
        if t >= next_report - 1e-9:
            for leg, s in states.items():
                if s is not None:
                    h.receive(leg, s, t)
            next_report += report
        h.tick(t)
        t = round(t + period, 6)
    return t


def test_heading_integrates_the_mean_yaw_rate():
    """Four legs that report 0.05 rad/s with YAW_VALID; a fifth value (a leg without the flag) is left out."""
    h = C.Heading()
    assert h.report() is None
    states = {1: _yaw_state(50), 2: _yaw_state(50), 3: _yaw_state(50), 4: _yaw_state(900, valid=False)}
    _run_heading(h, 2.0, 0.0, states)
    r = h.report()
    assert abs(r["heading"] - 0.05 * 1.99) < 1e-6 and r["missed"] == 0.0
    # the mean of the valid legs, left positive and right negative
    h = C.Heading()
    _run_heading(h, 1.0, 0.0, {1: _yaw_state(-40), 2: _yaw_state(-20)})
    assert abs(h.report()["heading"] - (-0.03 * 0.99)) < 1e-6


def test_heading_missed_while_no_leg_is_valid():
    """Null until a valid value has arrived; then a gap (no leg with YAW_VALID, or every report older than
    FRESH_SECONDS) counts into missed and leaves the heading as it was."""
    h = C.Heading()
    t = _run_heading(h, 0.5, 0.0, {1: _yaw_state(0, valid=False)})
    assert h.report() is None
    t = _run_heading(h, 1.0, t, {1: _yaw_state(100)})
    before = h.report()["heading"]
    t = _run_heading(h, 1.0, t, {1: _yaw_state(100, valid=False)})
    r = h.report()
    assert r["heading"] == before and abs(r["missed"] - 1.0) < 0.011
    t = _run_heading(h, 1.0, t, {1: _yaw_state(100)})
    before = h.report()["heading"]
    t = _run_heading(h, 1.0, t, {1: None})  # silent: the last report (0.1 s before) counts until FRESH_SECONDS
    fresh = C.FRESH_SECONDS - 0.1
    r = h.report()
    assert abs(r["missed"] - (1.0 + 1.0 - fresh)) < 0.02
    assert abs(r["heading"] - before - 0.1 * fresh) < 0.002


def test_status_carries_the_heading():
    import json

    server, robot, speed, t = _walking_with_speed()
    legs = {i + 1: o for i, o in enumerate(robot.out)}
    assert "yaw" not in speed.status(legs)
    h = C.Heading()
    assert speed.status(legs, h)["yaw"] is None
    _run_heading(h, 0.5, 0.0, {1: _yaw_state(20)})
    s = json.loads(json.dumps(speed.status(legs, h)))
    assert set(s["yaw"]) == {"heading", "missed"} and s["yaw"]["heading"] > 0
