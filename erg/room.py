"""The robot placed in a room measured by Dyne (Issue #61).

Dyne exports the shape of a real room for MuJoCo (`dyne-mjcf`): an MJCF file whose world body holds only static
geoms (a floor plane and boxes for walls, furniture and unobserved regions), and a JSON file listing the free floor
where a robot's centre can be placed (`room_spawn.json`, format "dyne-room-spawn 1"). The contract between Dyne and
erg (pena-meta `contracts.md`, "Environment export"; decided 2026-11-28): z up, the top of the floor at z = 0, metres.

The room is a place to train and evaluate only: the policy does not observe it (decided by the maintainer,
2026-11-27). So the robot model is unchanged; this module only replaces its flat floor with the room's geoms.

- `load(room_xml, x, y, yaw)` returns the robot's model with the room's geoms in place of the floor and the robot's
  torso at (x, y) and heading yaw, at the height where the MJCF places it above a floor at z = 0. The robot's options,
  joints, actuators and sensors are those of models/quadruped.xml, unchanged, so erg.robot and erg.env work on it.
- `spawn_points(room_spawn_json)` lists the free floor points; `pick_spawn(points, seed)` chooses one point and a
  heading from a seed, so a run in a room is reproducible.
"""

import json
from pathlib import Path

import mujoco
import numpy as np

from erg import robot

SPAWN_FORMAT = "dyne-room-spawn 1"
ROBOT_FLOOR = "floor"  # the flat floor of models/quadruped.xml, replaced by the room's geoms


def _room_geoms(room: mujoco.MjSpec) -> list:
    if room.worldbody.bodies:
        raise ValueError("the room must hold only static geoms in its world body (no bodies)")
    geoms = list(room.worldbody.geoms)
    if not geoms:
        raise ValueError("the room has no geoms")
    return geoms


def load(room_xml: Path, x: float, y: float, yaw: float = 0.0) -> mujoco.MjModel:
    """The robot at (x, y) with heading yaw (radians, about z) in the room of room_xml."""
    room = mujoco.MjSpec.from_file(str(room_xml))
    spec = mujoco.MjSpec.from_file(str(robot.MODEL_PATH))
    floor = spec.geom(ROBOT_FLOOR)
    spec.delete(floor)
    for g in _room_geoms(room):
        # like the robot's own floor: the room touches the robot's parts, the room's parts do not touch each other
        spec.worldbody.add_geom(
            name=f"room_{g.name}" if g.name else "",
            type=g.type,
            pos=g.pos,
            quat=g.quat,
            size=g.size,
            friction=g.friction,
            condim=g.condim,
            rgba=g.rgba,
            contype=0,
            conaffinity=1,
        )
    torso = spec.body("torso")
    torso.pos = [x, y, torso.pos[2]]
    torso.quat = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    return spec.compile()


def spawn_points(room_spawn_json: Path) -> np.ndarray:
    """The free floor points of a room, shape (n, 2), in the order the file lists its rectangles."""
    spawn = json.loads(Path(room_spawn_json).read_text())
    if spawn.get("format") != SPAWN_FORMAT:
        raise ValueError(f"expected format {SPAWN_FORMAT!r}, got {spawn.get('format')!r}")
    if spawn.get("units") != "m":
        raise ValueError("expected units in metres")
    ox, oy = spawn["grid"]["origin"]
    sx, sy = spawn["grid"]["spacing"]
    points = []
    for x0, y0, x1, y1 in spawn["rectangles"]:
        i0, i1 = round((x0 - ox) / sx), round((x1 - ox) / sx)
        j0, j1 = round((y0 - oy) / sy), round((y1 - oy) / sy)
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                # six decimals, as Dyne writes them (1 µm)
                points.append((round(ox + i * sx, 6), round(oy + j * sy, 6)))
    points = np.array(points, dtype=float).reshape(-1, 2)
    if len(points) != spawn["spawn_points"]:
        raise ValueError(f"the rectangles give {len(points)} points, the file says {spawn['spawn_points']}")
    return points


def pick_spawn(points: np.ndarray, seed: int) -> tuple:
    """A free floor point and a heading in [-pi, pi), chosen from the seed."""
    rng = np.random.default_rng(seed)
    x, y = points[rng.integers(len(points))]
    return float(x), float(y), float(rng.uniform(-np.pi, np.pi))
