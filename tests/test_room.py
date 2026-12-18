"""The robot in a room measured by Dyne (Issue #61).

The room files in tests/data are small and written by hand in the format of Dyne's MJCF room export (dyne-mjcf,
physical-edge-native/dyne#193): static geoms in the world body, z up, floor top at z = 0, metres. When erg pins a Dyne
release with the export, a test with Dyne's own example room is added.

Pass criteria:
- the spawn points are the grid points inside the listed rectangles, as many as the file says, and none is inside a box;
- picking a spawn point and heading from a seed gives the same choice every time;
- in the room, the robot model has the same joints, actuators and sensors as models/quadruped.xml, its flat floor is
  replaced by the room's geoms, and its torso starts at the chosen point and heading;
- placed at every spawn point in the standing posture, the robot stands for 2 s (torso above 0.10 m, tilt under
  10 degrees) and only its feet touch the room;
- the same run twice gives the same state bit for bit.
"""

from pathlib import Path

import mujoco
import numpy as np
import pytest

from erg import robot, room

DATA = Path(__file__).resolve().parent / "data"
ROOM = DATA / "room_small.xml"
SPAWN = DATA / "room_small_spawn.json"


def names(m, obj, n):
    return [mujoco.mj_id2name(m, obj, i) for i in range(n)]


def test_spawn_points():
    p = room.spawn_points(SPAWN)
    assert p.tolist() == [[0.2, 0.2], [0.3, 0.2], [0.4, 0.2], [0.5, 0.2], [0.6, 0.2], [0.2, 0.3]]
    m = room.load(ROOM, 0.0, 0.0)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    for g in range(m.ngeom):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX and m.geom_bodyid[g] == 0:
            lo, hi = d.geom_xpos[g][:2] - m.geom_size[g][:2], d.geom_xpos[g][:2] + m.geom_size[g][:2]
            assert not np.any(np.all((p >= lo) & (p <= hi), axis=1))


def test_pick_spawn_is_seeded():
    p = room.spawn_points(SPAWN)
    assert room.pick_spawn(p, 7) == room.pick_spawn(p, 7)
    picks = {room.pick_spawn(p, s)[:2] for s in range(50)}
    assert len(picks) > 1 and all(list(xy) in p.tolist() for xy in picks)


def test_wrong_spawn_format_is_refused(tmp_path):
    bad = tmp_path / "spawn.json"
    bad.write_text(SPAWN.read_text().replace("dyne-room-spawn 1", "dyne-room-spawn 2"))
    with pytest.raises(ValueError):
        room.spawn_points(bad)


def test_robot_in_room():
    plain = robot.load()
    m = room.load(ROOM, 0.4, 0.2, yaw=0.5)
    for obj, n in ((mujoco.mjtObj.mjOBJ_JOINT, "njnt"), (mujoco.mjtObj.mjOBJ_ACTUATOR, "nu"),
                   (mujoco.mjtObj.mjOBJ_SENSOR, "nsensor")):
        assert names(m, obj, getattr(m, n)) == names(plain, obj, getattr(plain, n))
    geoms = names(m, mujoco.mjtObj.mjOBJ_GEOM, m.ngeom)
    assert room.ROBOT_FLOOR not in geoms
    assert {"room_Floor", "room_Bounds_000", "room_Solid_000"} <= set(geoms)
    assert m.opt.timestep == plain.opt.timestep and m.opt.integrator == plain.opt.integrator
    d = mujoco.MjData(m)
    mujoco.mj_resetData(m, d)
    assert np.array_equal(d.qpos[:3], [0.4, 0.2, plain.body_pos[1][2]])
    assert np.allclose(d.qpos[3:7], [np.cos(0.25), 0, 0, np.sin(0.25)])


def stand(m, seconds=2.0):
    d = mujoco.MjData(m)
    robot.reset_standing(m, d)
    floor = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0]
    feet = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"{leg}_foot") for leg in robot.LEGS}
    for _ in range(round(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
        for c in d.contact[: d.ncon]:
            pair = {c.geom1, c.geom2}
            if pair & set(floor):
                assert pair - set(floor) <= feet
    return d


@pytest.mark.parametrize("i", range(6))
def test_stands_at_every_spawn_point(i):
    x, y = room.spawn_points(SPAWN)[i]
    m = room.load(ROOM, x, y, yaw=1.0)
    d = stand(m)
    assert d.qpos[2] > 0.10
    up = d.xmat[1].reshape(3, 3)[:, 2]
    assert np.degrees(np.arccos(up[2])) < 10


def test_same_run_twice_is_bit_identical():
    x, y, yaw = room.pick_spawn(room.spawn_points(SPAWN), 3)
    a = stand(room.load(ROOM, x, y, yaw), 1.0)
    b = stand(room.load(ROOM, x, y, yaw), 1.0)
    assert np.array_equal(a.qpos, b.qpos) and np.array_equal(a.qvel, b.qvel)
