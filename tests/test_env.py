"""The environment with one controller per leg (Issue #11).

Pass criteria:
- the same seed, command and actions give the same observations bit for bit on repeated runs;
  a different seed gives different observations;
- every observation value equals the MuJoCo state it stands for: joint positions and speeds equal qpos and qvel
  bit for bit, loads equal actuator force / stall torque bit for bit, the contact flag follows the touch sensor;
- the IMU reads like an IMU: the gyroscope equals the torso's angular velocity in its own frame (to 1e-12 rad/s;
  computed by MuJoCo along another path, so only rounding may differ) and, standing still, the accelerometer
  reads gravity (+9.81 m/s^2 on z, within 0.05 m/s^2, the small remaining sway);
- actions outside the joint ranges are clipped to the ranges;
- commands drawn at reset (Issue #27) stay inside COMMAND_MAX in both directions, cover both signs, and the same seed
  gives the same command bit for bit; a given command is used as given;
- the forward limit is within what the servos allow (design record 2026-11-25-walking-targets.md): with the leg
  length of the standing model, the hip turns at under half the no-load speed while the foot is on the ground
  (the servo is loaded), and the foot can be brought forward in the air (unloaded) at under the no-load speed when
  each foot is on the ground STANCE_FRACTION of the time.
"""

import mujoco
import numpy as np

from erg import exactmath, robot
from erg.env import ACT_SIZE, COMMAND_MAX, N_LEGS, OBS_SIZE, STANCE_FRACTION, Env

COMMAND = (0.2, -0.1, 0.3)


def run(seed, steps=50):
    env = Env()
    obs = [env.reset(seed, COMMAND)]
    rng = np.random.Generator(np.random.PCG64(1))
    for _ in range(steps):
        a = robot.STAND.reshape(N_LEGS, ACT_SIZE) + rng.uniform(-0.1, 0.1, (N_LEGS, ACT_SIZE))
        obs.append(env.step(a))
    return np.array(obs)


def test_deterministic():
    a, b = run(7), run(7)
    assert a.shape == (51, N_LEGS, OBS_SIZE)
    assert np.array_equal(a.view(np.uint64), b.view(np.uint64))
    assert not np.array_equal(a, run(8))


def test_observation_matches_state():
    env = Env()
    env.reset(3, COMMAND)
    for _ in range(25):
        obs = env.step(robot.STAND.reshape(N_LEGS, ACT_SIZE))
    d = env.data
    for i, leg in enumerate(robot.LEGS):
        o = obs[i]
        joints = slice(3 * i, 3 * i + 3)
        assert np.array_equal(o[0:3], d.qpos[7:][joints])
        assert np.array_equal(o[3:6], d.qvel[6:][joints])
        assert np.array_equal(o[6:9], d.actuator_force[joints] / robot.SERVO_STALL_TORQUE)
        assert np.max(np.abs(o[12:15] - d.qvel[3:6])) < 1e-12  # free joint angular velocity is in the body frame
        assert abs(o[11] - 9.81) < 0.05 and np.max(np.abs(o[9:11])) < 0.05
        touch = d.sensordata[env.model.sensor(f"{leg}_touch").adr[0]]
        assert touch > 0 and o[15] == 1.0  # standing: every foot is pressed
        s, c = exactmath.sincos(2 * exactmath.PI * env.phase[i])
        assert np.array_equal(o[16:18], [c, s])  # gait phase (#51), with erg.exactmath (#54)
        assert np.array_equal(o[18:21], COMMAND)
        assert np.array_equal(o[21:25], np.eye(N_LEGS)[i])


def test_actions_are_clipped():
    env = Env()
    env.reset(0)
    env.step(np.full((N_LEGS, ACT_SIZE), 100.0))
    assert np.array_equal(env.data.ctrl, env.model.actuator_ctrlrange[:, 1])


def test_foot_in_air_reads_no_contact():
    env = Env()
    env.reset(0)
    env.data.qpos[2] += 0.2  # lift the robot
    mujoco.mj_forward(env.model, env.data)
    assert np.all(env.observe()[:, 15] == 0.0)


def test_commands_are_drawn_inside_the_ranges():
    env = Env()
    drawn = np.array([env.reset(seed)[0, 18:21] for seed in range(200)])
    assert np.all(np.abs(drawn) <= COMMAND_MAX)
    assert np.all(drawn.min(axis=0) < 0) and np.all(drawn.max(axis=0) > 0)  # both directions
    again = np.array([env.reset(seed)[0, 18:21] for seed in range(5)])
    assert np.array_equal(again.view(np.uint64), drawn[:5].view(np.uint64))
    assert np.array_equal(env.reset(0, COMMAND)[0, 18:21], COMMAND)


def test_forward_limit_is_within_the_servo_speed():
    m = robot.load()
    d = mujoco.MjData(m)
    robot.reset_standing(m, d)
    hip_flexion = d.xpos[m.body("FL_thigh").id][2]
    sole = d.geom("FL_foot").xpos[2] - m.geom("FL_foot").size[0]
    leg = hip_flexion - sole
    assert 0.14 < leg < 0.18, leg
    stance = COMMAND_MAX[0] / leg  # hip speed with the foot on the ground, rad/s
    swing = stance * STANCE_FRACTION / (1 - STANCE_FRACTION)  # bringing the foot forward in the air
    assert stance < robot.SERVO_NO_LOAD_SPEED / 2, stance
    assert swing < robot.SERVO_NO_LOAD_SPEED, swing


def test_reach_reading_for_three_part_commands():
    """Issue #163: each part within 20 % of the commanded part, with a floor of 5 % of COMMAND_MAX; a fall never
    counts."""
    from erg import env as env_mod
    c = (0.2, 0.0, 0.3)
    assert env_mod.reached((0.17, 0.005, 0.25), c)  # 15 %, under the sideways floor (0.006), 17 %
    assert not env_mod.reached((0.15, 0.0, 0.3), c)  # forward 25 % off
    assert not env_mod.reached((0.2, 0.01, 0.3), c)  # sideways over the floor
    assert env_mod.reached((0.2, 0.0, 0.03), (0.2, 0.0, 0.0))  # turn under its floor (0.04 rad/s)
    assert not env_mod.reached((0.2, 0.0, 0.3), c, fell=True)


def test_command_ramp():
    """Issue #157: with command_ramp, the command in the observations rises linearly from zero to the target over the
    ramp, the same in both forms; without it, the full command is seen at once."""
    import numpy as np
    from erg import env as env_mod, robot
    target = np.array([0.3, 0.0, 0.2])
    for central in (False, True):
        e = env_mod.Env(central=central, command_ramp=1.0)
        obs = e.reset(0, target)
        steps = round(1.0 / robot.CONTROL_PERIOD)
        assert np.allclose(e.command, target * robot.CONTROL_PERIOD)
        for _ in range(steps):
            obs = e.step(np.tile(robot.STAND, 1).reshape(-1) if central else robot.STAND.reshape(4, 3))
        assert np.array_equal(e.command, target)
        seen = obs[-3:] if central else obs[0, 18:21]
        assert np.array_equal(seen, target)
    e = env_mod.Env()
    e.reset(0, target)
    assert np.array_equal(e.command, target)
