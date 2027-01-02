"""The leg's own guard on its goals (Issue #242): erg/leg_guard.py and the leg firmware's guard.c.

Pass criteria (all from the MuJoCo model; the numbers are to be checked on the bench):
- C equals Python: the clamp bit for bit on 2,000 random goals per leg and joint and on the range ends; the stall
  rule's verdict on random sequences of load and speed readings;
- the range is inside the model's joint range and holds the standing posture, the crouch and the righting
  sequence's folded legs;
- inside the range nothing touches: no contact between the legs and the torso, battery tray or holders in 1,000
  random four-leg poses and at the 4,096 corners of the four legs' ranges combined two legs at a time (front and
  hind pairs);
- the base controller's walks stay in the range except the front legs' inward abduction in fast turns, by at most
  0.08 rad, and with its goals clamped the robot still walks: no fall, and the forward speed and the turning rate
  within 20 % of the unclamped run's, at (0.15, 0, 0), (0.1, 0, 0.8) and (0.1, 0, -0.8);
- the stall rule never fires in those walks or in standing up from the crouch, with the servo model's drive torque
  as the load reading and the joint speed in steps per second.

Written with an AI assistant.
"""

import itertools
import struct

import mujoco
import numpy as np
import pytest

from erg import base_controller as bc
from erg import body_targets, env as env_mod, leg_guard as G, righting, robot
from erg.servo import ServoParams

STEPS_PER_RAD = 4096 / (2 * np.pi)


def _h(d):
    return struct.pack("<d", d)[::-1].hex()


def test_c_equals_python(host):
    rng = np.random.Generator(np.random.PCG64(242))
    lines, want = [], []
    for leg in range(4):
        for j in range(3):
            lo, hi = G.GOAL_RANGE[leg][j]
            for q in [*rng.uniform(-3.2, 3.2, 2000), lo, hi, np.nextafter(lo, -9), np.nextafter(hi, 9)]:
                lines.append(f"gclamp {leg} {j} {_h(float(q))}")
                want.append(_h(G.clamp(leg, j, float(q))))
    assert [g.strip() for g in host(lines)] == want
    lines, want, w = ["gstall_init"], [None], G.StallWatch()
    for _ in range(3000):
        stalled = rng.random() < 0.7
        loads = [int(x) for x in rng.integers(880, 1001, 3) * rng.choice([-1, 1], 3)] if stalled else \
            [int(x) for x in rng.integers(-1000, 1001, 3)]
        speeds = [int(x) for x in rng.integers(-80, 81, 3)]
        lines.append("gstall " + " ".join(map(str, loads + speeds)))
        want.append(str(int(w.step(loads, speeds))))
    got = host(lines)
    assert [g for g, x in zip(got, want) if x is not None] == [x for x in want if x is not None]
    assert "1" in want and "0" in want


def test_range_holds_the_postures():
    m = robot.load()
    for leg in range(4):
        for j in range(3):
            lo, hi = G.GOAL_RANGE[leg][j]
            assert m.actuator_ctrlrange[3 * leg + j, 0] <= lo < hi <= m.actuator_ctrlrange[3 * leg + j, 1]
    for pose in (robot.STAND, body_targets.CROUCH, np.tile(righting.FOLD_LEG, 4)):
        assert all(G.clamp(i // 3, i % 3, float(q)) == q for i, q in enumerate(pose))


def _contact(m, d, q):
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    d.qpos[:] = 0
    d.qpos[2], d.qpos[3] = 1.0, 1.0
    d.qpos[7:] = q
    mujoco.mj_forward(m, d)
    return any(floor not in (c.geom1, c.geom2) and c.dist < 0 for c in d.contact[:d.ncon])


def test_nothing_touches_inside_the_range():
    m = robot.load()
    d = mujoco.MjData(m)
    box = np.array([r for leg in G.GOAL_RANGE for r in leg])
    rng = np.random.default_rng(0)
    assert not any(_contact(m, d, rng.uniform(box[:, 0], box[:, 1])) for _ in range(1000))
    for pair in ((0, 1), (2, 3)):
        for corner in itertools.product(*(box[3 * leg + j] for leg in pair for j in range(3))):
            q = robot.STAND.copy()
            for k, leg in enumerate(pair):
                q[3 * leg:3 * leg + 3] = corner[3 * k:3 * k + 3]
            assert not _contact(m, d, q), (pair, corner)


def _walk(command, clamp, seconds=8.0, seed=0):
    """The base controller's walk (as erg.base_controller.run), with its goals clamped or not; returns the goals,
    the stall verdicts, the mean forward speed and turning rate over the last 4 s, and whether it fell."""
    e = env_mod.Env(links="neighbours", wire=False, servo=ServoParams(), randomize_servo=True,
                    command_ramp=bc.COMMAND_RAMP)
    obs = e.reset(seed, command)
    ctrls = [bc.LegController(leg) for leg in robot.LEGS]
    watches = [G.StallWatch() for _ in robot.LEGS]
    goals, fired, fwd, yaw = [], False, [], []
    torso = e.model.body("torso").id
    for k in range(round(seconds / bc.DT)):
        outs = [c.step(bc.leg_input(obs[i], leg), None) for i, (c, leg) in enumerate(zip(ctrls, robot.LEGS))]
        t = np.array([list(o.targets) for o in outs])
        if clamp:
            t = np.array([[G.clamp(i, j, float(t[i, j])) for j in range(3)] for i in range(4)])
        goals.append(t.ravel())
        actions = np.array([list(t[i]) + list(o.message) for i, o in enumerate(outs)])
        obs = e.step(actions, freq=[o.freq for o in outs])
        load = np.round(e.data.actuator_force / e.servo.p.stall_torque * 1000)
        speed = np.round(e.data.qvel[6:] * STEPS_PER_RAD)
        for i, w in enumerate(watches):
            fired |= w.step(load[3 * i:3 * i + 3], speed[3 * i:3 * i + 3])
        if k * bc.DT >= seconds - 4.0:
            fwd.append(float(e.data.qvel[0]))
            yaw.append(float(e.data.qvel[5]))
    fell = e.data.xpos[torso, 2] < 0.06
    return np.array(goals), fired, float(np.mean(fwd)), float(np.mean(yaw)), bool(fell)


@pytest.mark.parametrize("command", [(0.15, 0.0, 0.0), (0.1, 0.0, 0.8), (0.1, 0.0, -0.8)])
def test_walks_stay_in_the_range_and_still_walk_when_clamped(command):
    goals, fired, fwd, yaw, fell = _walk(command, clamp=False)
    box = np.array([r for leg in G.GOAL_RANGE for r in leg])
    over = np.maximum(box[:, 0] - goals.min(0), 0) + np.maximum(goals.max(0) - box[:, 1], 0)
    assert np.all(over[[1, 2, 4, 5, 6, 7, 8, 9, 10, 11]] == 0) and over.max() <= 0.08, np.round(over, 3)
    assert not fired and not fell
    _, fired_c, fwd_c, yaw_c, fell_c = _walk(command, clamp=True)
    assert not fired_c and not fell_c
    assert abs(fwd_c - fwd) <= 0.2 * max(abs(fwd), 0.02)
    assert abs(yaw_c - yaw) <= 0.2 * max(abs(yaw), 0.1)


def test_standing_up_does_not_trip_the_stall_rule():
    m = robot.load()
    from erg import servo as servo_mod

    m, sv = servo_mod.load(ServoParams())
    d = body_targets._start(m, sv, body_targets.CROUCH)
    body_targets._settle(m, d, body_targets.CROUCH, body_targets.SETTLE_STEPS, sv)
    watches = [G.StallWatch() for _ in robot.LEGS]
    steps = round(body_targets.STAND_UP_SECONDS / m.opt.timestep)
    substeps = round(robot.CONTROL_PERIOD / m.opt.timestep)
    for k in range(steps + round(1.0 / m.opt.timestep)):
        a = min((k + 1) / steps, 1.0)
        body_targets._step(m, d, sv, (1 - a) * body_targets.CROUCH + a * robot.STAND)
        if k % substeps == 0:
            load = np.round(d.actuator_force / sv.p.stall_torque * 1000)
            speed = np.round(d.qvel[6:] * STEPS_PER_RAD)
            for i, w in enumerate(watches):
                assert not w.step(load[3 * i:3 * i + 3], speed[3 * i:3 * i + 3])


def test_servo_voltage_and_temperature_are_parsed(host):
    """The firmware's 8-byte read (position, speed, load, voltage, temperature; Issue #242) against erg.sts."""
    from erg import sts

    rng = np.random.Generator(np.random.PCG64(8))
    for _ in range(200):
        id_, err = int(rng.integers(1, 15)), int(rng.integers(0, 256))
        pos, spd, load = int(rng.integers(0, 4096)), int(rng.integers(-3000, 3000)), int(rng.integers(-1000, 1001))
        volt, temp = int(rng.integers(0, 256)), int(rng.integers(0, 256))
        data = [pos & 0xFF, pos >> 8, *sts.to_sign_magnitude(spd, 15).to_bytes(2, "little"),
                *sts.to_sign_magnitude(load, 10).to_bytes(2, "little"), volt, temp]
        r = sts.reply(id_, err, data)
        assert host([f"parse8 {id_} {r.hex()}"])[0].split() == [str(x) for x in (0, pos, spd, load, err, volt, temp)]
    bad = bytearray(sts.reply(3, 0, [0] * 8))
    bad[-1] ^= 1
    assert host([f"parse8 3 {bytes(bad).hex()}"])[0].split()[0] == "-4"
    assert host([f"parse8 3 {sts.reply(3, 0, [0] * 6).hex()}"])[0].split()[0] == "-3"


def test_constants_are_the_same_in_c():
    import re
    from pathlib import Path

    from erg import supervisor

    fw = Path(__file__).resolve().parent.parent / "firmware" / "leg-esp32" / "main"
    h = dict(re.findall(r"#define (GUARD_\w+) (\d+)", (fw / "guard.h").read_text(encoding="utf-8")))
    assert (int(h["GUARD_STALL_LOAD"]), int(h["GUARD_STALL_SPEED"]), int(h["GUARD_STALL_PERIODS"])) == \
        (G.STALL_LOAD, G.STALL_SPEED, G.STALL_PERIODS)
    assert int(h["GUARD_SERVO_STALLED"]) == G.SERVO_STALLED == supervisor.SERVO_STALLED == 12
    sv = (fw / "supervisor.h").read_text(encoding="utf-8")
    names = re.search(r"enum \{\s*SV_NONE,(.*?)\};", sv, re.S).group(1).replace("\n", " ").split(",")
    assert [n.strip() for n in names].index("SV_SERVO_STALLED") + 1 == 12


def test_a_joint_outside_the_range_comes_in_slowly(host):
    """The coordinator's addition (2027-01-01): at power-on or after a fall a joint may stand outside the range. On
    "stand" the ramp starts where it is and brings it in at the ramp's speed: the first goal is the present angle,
    no period's goal moves further than the ramp's step, and it ends at the standing posture. C equals Python."""
    n = 100  # the firmware's ramp periods at ERG_START_RAMP_MS = 2000
    starts = {0: (0.6, 1.7, -2.6), 1: (-0.6, -0.3, -0.2), 2: (2.2, 1.79, -2.6), 3: (-1.0, 0.0, -1.0)}
    lines, want = [], []
    for leg, start in starts.items():
        stand = robot.STAND[3 * leg:3 * leg + 3]
        for j in range(3):
            goals = []
            for k in range(n + 5):
                raw = start[j] if k <= 0 else float(stand[j]) if k >= n else start[j] + (stand[j] - start[j]) * (k / n)
                g = G.clamp_from(leg, j, raw, start[j])
                goals.append(g)
                lines.append(f"gclampfrom {leg} {j} {_h(raw)} {_h(start[j])}")
                want.append(_h(g))
            assert goals[0] == start[j] and goals[-1] == stand[j]
            step = abs(stand[j] - start[j]) / n
            assert np.max(np.abs(np.diff(goals))) <= step + 1e-12
            # the plain clamp would have jumped at once
            assert abs(G.clamp(leg, j, start[j]) - start[j]) == max(0.0, G.GOAL_RANGE[leg][j][0] - start[j],
                                                                    start[j] - G.GOAL_RANGE[leg][j][1])
    assert [g.strip() for g in host(lines)] == want
