"""Drive the robot from the PC's keyboard through the bridge board (Issue #244). Not yet run with the boards.

    uv run python scripts/command_client.py --port COM7        (the bridge board's USB port; needs `uv sync --extra bench`)
    uv run python scripts/command_client.py --sim              (four simulated legs' supervisors, no hardware)

A small window takes the keys. **The robot stops when this program loses control**: the window loses the keyboard
focus, the window is closed, the program ends, or the USB link fails. Then nothing more is sent, and the legs' alive
timeout (0.3 s) damps them as well.

Keys: Enter take control | r ready | s stand | w walk | x stop walking | l lie down | e reset (after a stop) |
arrows: forward/back and turning | a, d: sideways | 0: velocity zero | SPACE: STOP | q: quit.

--speed-port PORT: the speed comes from a local program (UDP on 127.0.0.1, {"seq", "vx", "vy", "wz"}, about 10 per
second), used only after the operator takes control or resets, cut to --forward-min/--forward-max, --sideways-max and
--turning-max; older than 0.3 s gives zero, older than 1.0 s a stop; any stop or velocity key ends it until the next
reset. A status reply goes back to the sender 10 times a second (erg/command_client.py, SpeedInput), with erg's
heading from the legs' yaw rates ("yaw", erg/command_client.py, Heading; #262).

--foot-stop: every key is a stop (a second USB keyboard on the floor, for an operator carrying something); the modes
are given with the window's buttons. The window still needs the focus: losing it stops the robot as well.

Written with an AI assistant.
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from erg import command_client as C  # noqa: E402
from erg import messages as M  # noqa: E402
from erg import supervisor as S  # noqa: E402

STATE_NAMES = ["off", "lying", "standing up", "standing", "walking", "lying down", "damping", "fault"]


class SimRobot:
    def __init__(self):
        self.legs = [S.Supervisor(()) for _ in range(4)]
        self.k = [0] * 4
        self.inbox = []
        self.last = 0.0

    def send(self, packet):
        self.inbox.append(packet)

    def receive(self):
        now = time.monotonic()
        if now - self.last < 0.02:
            return []
        self.last = now
        packets, self.inbox = self.inbox, []
        out = []
        for i, sv in enumerate(self.legs):
            done = sv.state in (M.STANDING_UP, M.LYING_DOWN) and self.k[i] >= 50
            before = sv.state
            o = sv.step(S.Inputs(packets, motion_done=done))
            self.k[i] = self.k[i] + 1 if o.state == before else 0
            out.append(M.encode(M.Message(M.LEG_STATE, sender=i + 1, leg=M.LegState(o.state, o.reason))))
        return out

    def close(self):
        pass


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", help="the bridge board's serial port")
    ap.add_argument("--sim", action="store_true", help="simulated legs instead of the bridge")
    ap.add_argument("--foot-stop", action="store_true", help="every key is a stop; modes from the window's buttons")
    ap.add_argument("--speed-port", type=int, help="take the speed from a local program over UDP on 127.0.0.1 (#258)")
    ap.add_argument("--forward-min", type=float, default=0.0)
    ap.add_argument("--forward-max", type=float, default=0.10)
    ap.add_argument("--sideways-max", type=float, default=0.05)
    ap.add_argument("--turning-max", type=float, default=0.3)
    a = ap.parse_args()
    if not a.port and not a.sim:
        ap.error("give --port PORT or --sim")
    link = SimRobot() if a.sim else C.SerialLink(a.port)

    import tkinter as tk

    root = tk.Tk()
    root.title("erg command client")
    text = tk.StringVar(value="Press Enter to take control.")
    tk.Label(root, textvariable=text, justify="left", font=("TkFixedFont", 11), padx=12, pady=12).pack()
    buttons = tk.Frame(root)
    buttons.pack(pady=6)
    legs = {}
    t0 = time.monotonic()

    with C.CommandServer(link.send) as server:
        speed, sock, sender, next_status = None, None, None, 0.0
        heading = C.Heading()  # #262: erg's heading from the legs' yaw rates, in the speed input's status
        if a.speed_port:
            import json
            import socket

            speed = C.SpeedInput(server, ((a.forward_min, a.forward_max), (-a.sideways_max, a.sideways_max),
                                          (-a.turning_max, a.turning_max)))
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(("127.0.0.1", a.speed_port))
            sock.setblocking(False)
        target = {"forward": 0.0, "sideways": 0.0, "turning": 0.0}

        def key(e):
            if C.handle_key(server, e.keysym, target, a.foot_stop) == "quit":
                root.destroy()

        def focus_out(_):
            server.lose_control("the window lost the keyboard focus")

        def loop():
            nonlocal sender, next_status
            try:
                now = time.monotonic() - t0
                if speed is not None:
                    while True:
                        try:
                            data, sender = sock.recvfrom(1024)
                        except (BlockingIOError, OSError):
                            break
                        speed.receive(data, now)
                    speed.tick(now, legs)
                    heading.tick(now)
                    if sender and now >= next_status:
                        sock.sendto(json.dumps(speed.status(legs, heading)).encode(), sender)
                        next_status = now + 0.1
                server.tick(now)
                for p in link.receive():
                    try:
                        m = M.decode(p)
                    except M.MessageError:
                        continue
                    if m.type == M.LEG_STATE and 1 <= m.sender <= 4:
                        legs[m.sender] = m.leg
                        heading.receive(m.sender, m.leg, now)
            except Exception as e:  # the link failed: stop sending, the legs time out
                server.lose_control(f"link: {e}")
            lines = [f"control: {'yes' if server.active else 'NO (' + (server.lost_reason or 'Enter to take') + ')'}",
                     "command: forward %.2f m/s, sideways %.2f m/s, turning %.2f rad/s" % server.command]
            for i, name in enumerate(("FL", "FR", "HL", "HR"), 1):
                s = legs.get(i)
                yaw = f", yaw {s.yaw_mrad_s} mrad/s" if s and s.flags & M.YAW_VALID else ""  # #271: the offsets
                lines.append(f"{name}: " + (f"{STATE_NAMES[s.state]} (reason {s.reason}{yaw})" if s else "no telemetry"))
            lines.append("FOOT STOP: every key stops" if a.foot_stop else
                         "keys: Enter r s w x l e, arrows a d 0, SPACE stop, q quit")
            text.set("\n".join(lines))
            root.after(10, loop)

        for label, action in (("take control", server.take_control), ("ready", lambda: server.mode(M.READY)),
                              ("stand", lambda: server.mode(M.STAND)), ("walk", lambda: server.mode(M.WALK)),
                              ("stop walking", lambda: server.mode(M.STOP_WALKING)),
                              ("lie down", lambda: server.mode(M.LIE_DOWN)), ("reset", lambda: server.mode(M.RESET)),
                              ("STOP", server.stop)):
            tk.Button(buttons, text=label, command=action, takefocus=0).pack(side="left", padx=2)
        root.bind("<Key>", key)
        root.bind("<FocusOut>", focus_out)
        root.protocol("WM_DELETE_WINDOW", root.destroy)
        root.after(10, loop)
        try:
            root.mainloop()
        finally:
            server.close()
            link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
