"""Images and videos of the simulated robot with its CAD parts (Issue #113). Every frame carries a label of what it
shows: that it is a simulation, the model's revision, the controller and the command.

    uv run python scripts/render.py stand [--out renders/]                       # three still views, PNG
    uv run python scripts/render.py walk --command 0.2,0,0 [--seconds 6] [--out renders/]   # MP4 (needs ffmpeg)

The simulation runs on the model used for training (erg.robot.load); its joint positions are then shown on the model
with the visual-only meshes (erg.visual), so the images show exactly the simulated motion. Only the meshes' group is
drawn: the collision shapes (boxes, capsules, spheres) are hidden. Off screen, set MUJOCO_GL=egl or osmesa.

Written with an AI assistant.
"""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

from erg import base_controller as bc  # noqa: E402
from erg import design, env as env_mod, robot, visual  # noqa: E402

WIDTH, HEIGHT = 1280, 720
VIEWS = {"front_left": (135.0, -20.0), "side": (90.0, -5.0), "top": (0.0, -89.0)}
FPS = 25


def label(img: np.ndarray, lines: list[str]) -> np.ndarray:
    im = Image.fromarray(img)
    draw = ImageDraw.Draw(im)
    for i, line in enumerate(lines):
        draw.text((16, 12 + 18 * i), line, fill=(255, 255, 255))
    return np.asarray(im)


def standing_qpos(seconds: float = 1.0) -> np.ndarray:
    m = robot.load()
    d = mujoco.MjData(m)
    robot.reset_standing(m, d)
    for _ in range(round(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    return d.qpos.copy()


def walking_qpos(command, seconds: float, seed: int = 0) -> list[np.ndarray]:
    """The base controller's walk (as erg.base_controller.run), one qpos per video frame."""
    e = env_mod.Env(links="neighbours", wire=True, command_ramp=bc.COMMAND_RAMP)
    obs = e.reset(seed, command)
    ctrls = [bc.LegController(leg) for leg in robot.LEGS]
    every = max(1, round(1.0 / (FPS * bc.DT)))
    frames = []
    for k in range(round(seconds / bc.DT)):
        outs = [c.step(bc.leg_input(obs[i], leg), None) for i, (c, leg) in enumerate(zip(ctrls, robot.LEGS))]
        actions = np.array([list(o.targets) + list(o.message) for o in outs])
        obs = e.step(actions, freq=[o.freq for o in outs])
        if k % every == 0:
            frames.append(e.data.qpos.copy())
    return frames


class Renderer:
    def __init__(self):
        self.model = visual.load()
        self.data = mujoco.MjData(self.model)
        self.r = mujoco.Renderer(self.model, HEIGHT, WIDTH)
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[:] = 0
        self.opt.geomgroup[visual.VISUAL_GROUP] = 1
        # show the floor too (in this rendering copy of the model only)
        self.model.geom_group[self.model.geom("floor").id] = visual.VISUAL_GROUP

    def frame(self, qpos, view, distance=0.75) -> np.ndarray:
        self.data.qpos[:] = qpos
        mujoco.mj_forward(self.model, self.data)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = self.data.xpos[self.model.body("torso").id]
        cam.lookat[2] = max(cam.lookat[2] - 0.05, 0.0)
        cam.distance, (cam.azimuth, cam.elevation) = distance, VIEWS[view]
        self.r.update_scene(self.data, cam, self.opt)
        return self.r.render()


def header(controller: str, command=None) -> list[str]:
    cmd = "" if command is None else f"; command vx={command[0]:g} m/s, vy={command[1]:g} m/s, yaw={command[2]:g} rad/s"
    return [f"Simulation (MuJoCo), body L1, model revision {design.MODEL_REVISION}; {controller}{cmd}",
            "CAD parts drawn for display only; the simulation collides simple shapes. Rendered by scripts/render.py"]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("what", choices=["stand", "walk"])
    ap.add_argument("--command", default="0.2,0,0", help="walk: vx,vy,yaw (m/s, m/s, rad/s)")
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--view", choices=sorted(VIEWS), default="front_left")
    ap.add_argument("--out", type=Path, default=Path("renders"))
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rend = Renderer()
    if args.what == "stand":
        q = standing_qpos()
        for view in VIEWS:
            img = label(rend.frame(q, view), header("standing posture, held by the servos") + [f"view: {view}"])
            path = args.out / f"stand_{view}.png"
            Image.fromarray(img).save(path)
            print(path)
        return 0
    command = tuple(float(x) for x in args.command.split(","))
    lines = header("base controller (per-leg, neighbours' messages only)", command)
    frames = [label(rend.frame(q, args.view, 0.9), lines) for q in walking_qpos(command, args.seconds)]
    if shutil.which("ffmpeg") is None:
        for i, f in enumerate(frames):
            Image.fromarray(f).save(args.out / f"walk_{i:04d}.png")
        print(f"ffmpeg not found: wrote {len(frames)} PNG frames to {args.out}")
        return 0
    path = args.out / "walk.mp4"
    p = subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s",
                        f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-pix_fmt", "yuv420p", "-c:v", "libx264", str(path)],
                       input=b"".join(f.tobytes() for f in frames), check=False)
    print(path)
    return p.returncode


if __name__ == "__main__":
    sys.exit(main())
