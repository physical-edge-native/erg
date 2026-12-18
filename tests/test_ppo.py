"""PPO training (Issue #42).

Pass criteria:
- the actor sizes are under the 8,192-parameter limit of Dyne's full mlp-actor (on the base controller since #82:
  5,910 per leg, 7,176 central; with the base gait's joint corrections of #51: 6,008 per leg, 6,784 central);
- for both forms and both action mappings, a very short training (1,024 environment steps, 2 environments) run
  twice with the same seed gives the same weights bit for bit, and a different seed gives different weights; every
  logged loss is finite;
- the reward rewards tracking: standing still scores higher with a zero command than with a forward command;
  the air-time reward (#49) is zero when no foot touches down or standing still is commanded, positive for a long
  step and negative for a very short one while moving is commanded; the command curriculum grows from
  CURRICULUM_START to 1 and keeps commands inside the scaled ranges;
  a fall is detected when the torso is low;
- the time per environment step and per training update is measured and printed (pytest -s).
"""

import mujoco
import numpy as np
import pytest
import torch

from erg import ppo, reward, robot
from erg.env import Env

STEPS = 1024


def run(form, seed, action="base"):
    cfg = ppo.Config(form=form, action=action, n_envs=2, rollout=64 if action == "gait" else 32, seed=seed)
    agent, timing = ppo.train(cfg, STEPS)
    weights = torch.cat([p.detach().flatten() for p in agent.parameters()]).numpy().copy()
    return weights, cfg.log, timing


def test_actor_sizes_fit_dyne():
    assert ppo.n_params(ppo.Agent("split").actor) == 5910  # #82
    assert ppo.n_params(ppo.Agent("central").actor) == 7176
    assert ppo.n_params(ppo.Agent("split", "gait").actor) == 6008  # 5,575 before #51
    assert ppo.n_params(ppo.Agent("central", "gait").actor) == 6784  # 6,204 before #51
    assert all(ppo.n_params(ppo.Agent(f, m).actor) <= 8192 for f in ("split", "central") for m in ("base", "gait"))


@pytest.mark.parametrize("action", ["base", "gait"])
@pytest.mark.parametrize("form", ["split", "central"])
def test_training_is_deterministic(form, action):
    a, log_a, timing = run(form, 3, action)
    b, _, _ = run(form, 3, action)
    c, _, _ = run(form, 4, action)
    assert np.array_equal(a.view(np.uint64), b.view(np.uint64))
    assert not np.array_equal(a, c)
    assert all(np.isfinite(e["policy_loss"]) and np.isfinite(e["value_loss"]) for e in log_a)
    print(f"\n{form}, {action}: {timing['env_seconds_per_step'] * 1e6:.0f} us per environment step, "
          f"{timing['update_seconds_per_step'] * 1e6:.0f} us of training update per step")


def test_reward_tracks_the_command():
    env = Env(central=True)
    env.reset(0)
    for _ in range(25):
        env.step(robot.STAND)
    still, _ = reward.reward(env.data, np.zeros(3), robot.STAND, robot.STAND)
    asked, _ = reward.reward(env.data, np.array([0.2, 0.0, 0.0]), robot.STAND, robot.STAND)
    assert still > asked
    assert not reward.fallen(env.data)
    env.data.qpos[2] = 0.05
    mujoco.mj_forward(env.model, env.data)
    assert reward.fallen(env.data)


def test_air_time_reward():
    moving, still = np.array([0.15, 0.0, 0.0]), np.zeros(3)
    none = np.zeros(4, dtype=bool)
    one = np.array([True, False, False, False])
    air = np.array([0.3, 0.0, 0.0, 0.0])
    assert reward.air_time_reward(none, air, moving) == 0.0  # no foot touches down
    assert reward.air_time_reward(one, air, still) == 0.0  # standing still is commanded
    assert reward.air_time_reward(one, air, moving) > 0.0  # a long step while moving is commanded
    assert reward.air_time_reward(one, np.array([0.05, 0, 0, 0]), moving) < 0.0  # a very short step


def test_command_curriculum():
    cfg = ppo.Config(form="central", action="gait", n_envs=2, rollout=32, seed=5)
    ppo.train(cfg, 640)
    scales = [e["command_scale"] for e in cfg.log]
    assert scales[0] == ppo.CURRICULUM_START
    assert all(a <= b for a, b in zip(scales, scales[1:])) and scales[-1] == 1.0
    w = ppo.Worker(cfg, 0)
    w.command_scale = 0.3
    for _ in range(50):
        w.reset()
        assert np.all(np.abs(w.env.command) <= 0.3 * np.array([0.23, 0.12, 0.8]) + 1e-12)


def test_learned_message_values_are_out_of_the_entropy_bonus():
    """Issue #140 (as gauss#32): in the split form the entropy bonus does not reach the learned message values,
    which the environment clips to [-1, 1]; the joint corrections and the clock correction keep it. The central
    form keeps it on every value."""
    import torch
    from erg import ppo
    from erg.env import ACT_SIZE, LEARNED, OBS_SIZE

    agent = ppo.Agent("split", action="gait")
    d = agent.dist(torch.zeros(2, 4, OBS_SIZE, dtype=torch.float64))
    ent = (d.entropy() * agent.entropy_mask()).sum()
    ent.backward()
    grad = agent.log_std.grad
    assert torch.all(grad[ACT_SIZE:ACT_SIZE + LEARNED] == 0.0)
    assert torch.all(grad[:ACT_SIZE] != 0.0) and grad[ACT_SIZE + LEARNED] != 0.0
    for form in ("split", "central"):  # the "base" action has no learned values (#82)
        assert torch.all(ppo.Agent(form).entropy_mask() == 1.0)
    assert torch.all(ppo.Agent("central", action="gait").entropy_mask() == 1.0)


def test_action_noise_is_logged_per_kind_of_output():
    """Issue #169 (pena-meta decision 2026-12-04): every progress entry has the action's standard deviation for the
    joint corrections, the clock correction and, in the split form, the learned message values."""
    import math
    from erg import ppo
    split_keys = {"std_joints", "std_messages", "std_clock"}
    for form, keys in (("split", split_keys), ("central", {"std_joints", "std_clock"})):
        noise = ppo.action_noise(ppo.Agent(form, action="gait"))
        assert set(noise) == keys
        assert all(math.isclose(v, math.exp(-1.0)) for v in noise.values())  # the Agent's initial log std
    for form in ("split", "central"):  # the base controller's adjustments (#82)
        noise = ppo.action_noise(ppo.Agent(form))
        assert set(noise) == {"std_freq", "std_foot", "std_step_height", "std_gains"}
        assert all(math.isclose(v, math.exp(-1.0)) for v in noise.values())
