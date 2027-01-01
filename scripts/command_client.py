"""Drive the robot from the PC's keyboard through the bridge board (Issue #244). Not yet run with the boards.

    uv run python scripts/command_client.py --port COM7        (the bridge board's USB port; needs `uv sync --extra bench`)
    uv run python scripts/command_client.py --sim              (four simulated legs' supervisors, no hardware)

A small window takes the keys. **The robot stops when this program loses control**: the window loses the keyboard
focus, the window is closed, the program ends, or the USB link fails. Then nothing more is sent, and the legs' alive
timeout (0.3 s) damps them as well.

Keys: Enter take control | r ready | s stand | w walk | x stop walking | l lie down | e reset (after a stop) |
arrows: forward/back and turning | a, d: sideways | 0: velocity zero | SPACE: STOP | q: quit.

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
STEP = {"forward": 0.05, "sideways": 0.04, "turning": 0.2}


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
    a = ap.parse_args()
    if not a.port and not a.sim:
        ap.error("give --port PORT or --sim")
    link = SimRobot() if a.sim else C.SerialLink(a.port)

    import tkinter as tk

    root = tk.Tk()
    root.title("erg command client")
    text = tk.StringVar(value="Press Enter to take control.")
    tk.Label(root, textvariable=text, justify="left", font=("TkFixedFont", 11), padx=12, pady=12).pack()
    legs = {}
    t0 = time.monotonic()

    with C.CommandServer(link.send) as server:
        target = {"forward": 0.0, "sideways": 0.0, "turning": 0.0}

        def set_target():
            server.set_target(target["forward"], target["sideways"], target["turning"])

        def key(e):
            k = e.keysym
            if k == "space":
                server.stop()
            elif k == "Return":
                server.take_control()
            elif k == "q":
                root.destroy()
            elif k in "rswxle" and len(k) == 1:
                server.mode({"r": M.READY, "s": M.STAND, "w": M.WALK, "x": M.STOP_WALKING, "l": M.LIE_DOWN,
                             "e": M.RESET}[k])
            else:
                delta = {"Up": ("forward", 1), "Down": ("forward", -1), "Left": ("turning", 1),
                         "Right": ("turning", -1), "a": ("sideways", 1), "d": ("sideways", -1)}.get(k)
                if k == "0":
                    target.update(forward=0.0, sideways=0.0, turning=0.0)
                elif delta:
                    target[delta[0]] += delta[1] * STEP[delta[0]]
                set_target()

        def focus_out(_):
            server.lose_control("the window lost the keyboard focus")

        def loop():
            try:
                server.tick(time.monotonic() - t0)
                for p in link.receive():
                    try:
                        m = M.decode(p)
                    except M.MessageError:
                        continue
                    if m.type == M.LEG_STATE and 1 <= m.sender <= 4:
                        legs[m.sender] = m.leg
            except Exception as e:  # the link failed: stop sending, the legs time out
                server.lose_control(f"link: {e}")
            lines = [f"control: {'yes' if server.active else 'NO (' + (server.lost_reason or 'Enter to take') + ')'}",
                     "command: forward %.2f m/s, sideways %.2f m/s, turning %.2f rad/s" % server.command]
            for i, name in enumerate(("FL", "FR", "HL", "HR"), 1):
                s = legs.get(i)
                lines.append(f"{name}: " + (f"{STATE_NAMES[s.state]} (reason {s.reason})" if s else "no telemetry"))
            lines.append("keys: Enter r s w x l e, arrows a d 0, SPACE stop, q quit")
            text.set("\n".join(lines))
            root.after(10, loop)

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
