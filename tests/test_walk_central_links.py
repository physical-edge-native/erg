"""Arm C0L of the walking ablations (#226): the whole-body policy behind the links to the leg boards.

The timing is gal's "C0 over links" without faults (gal/erg_walk.py, run_central with LinkModel()): the boards'
values reach the centre one control step old, the centre's joint targets reach the boards one step after it computes
them, the torso's inertial unit, the command and the centre's own previous output have no delay.
"""

import os
import sys

import numpy as np
import pytest
import torch

from erg.walk import arms, train
from erg.walk.env import WalkEnv

STEPS = 400


class Recorder:
    """A fixed policy (a random linear map of the observation) that keeps every observation it was given."""

    def __init__(self, obs_dim: int, act_dim: int, seed: int = 0):
        g = torch.Generator().manual_seed(seed)
        self.w = torch.randn(act_dim, obs_dim, generator=g) * 0.3
        self.seen = []

    def mean(self, obs: torch.Tensor) -> torch.Tensor:
        self.seen.append(obs[0].clone())
        return obs @ self.w.T


def configs():
    _, _, central = train.settings(["--out", "x", *arms.ALL["C0"]])
    _, _, links = train.settings(["--out", "x", *arms.ALL["C0L"]])
    return central, links


def run_links_env(cfg, seed, steps):
    """erg's training environment with central_links, driven as the trainer drives it."""
    env = WalkEnv(seed=seed, config=cfg)
    policy = Recorder(env.obs_dim, env.act_dim)
    obs, lin, applied = env.observe(), [], []
    for _ in range(steps):
        a = policy.mean(torch.as_tensor(obs, dtype=torch.float32)[None])[0].numpy()
        obs, _, done, info = env.step(a)
        lin.append(float(info["lin_err"]))
        applied.append(env.last_action.copy() if not done else None)
        if done:
            break
    return policy.seen, lin, applied


def test_arm_changes_only_the_timing():
    central, links = configs()
    assert {k: v for k, v in links.items() if k != "central_links"} == central and links["central_links"] is True
    assert "central_links" not in central
    a = train.make_model(*train.settings(["--out", "x", *arms.ALL["C0"]])[1:], 61, 12, 61)
    b = train.make_model(*train.settings(["--out", "x", *arms.ALL["C0L"]])[1:], 61, 12, 61)
    assert a.sizes() == b.sizes()
    with pytest.raises(SystemExit):
        train.settings(["--out", "x", "--form", "split", "--central-links"])


def test_timing_against_a_direct_emulation():
    """The same loop written out on the undelayed environment, as gal's runner does it."""
    central, links = configs()
    seen, lin, applied = run_links_env(links, seed=3, steps=STEPS)
    env = WalkEnv(seed=3, config=central)
    policy = Recorder(env.obs_dim, env.act_dim)
    table, own_last, cmd = env._obs().copy(), np.zeros(env.nu), np.zeros(env.nu)
    for t in range(len(lin)):
        obs = env._obs()
        table[0:9] = obs[0:9]  # on the centre: no delay
        table[45:57] = own_last
        out = policy.mean(torch.as_tensor(table, dtype=torch.float32)[None])[0].numpy()
        assert torch.equal(policy.seen[t], seen[t]), t
        own_last = np.clip(out, -central["action_clip"], central["action_clip"])
        _, _, done, info = env.step(cmd)  # the boards apply what they received: the targets of the step before
        assert float(info["lin_err"]) == lin[t]
        if done:
            break
        assert np.array_equal(env.last_action, applied[t])
        cmd = out
        table[9:45], table[57:61] = obs[9:45], obs[57:61]  # sent by the boards at t, at the centre at t + 1
    assert len(lin) > 20


def test_first_step_and_delays():
    _, links = configs()
    env = WalkEnv(seed=1, config=links)
    obs0 = env.observe()
    assert np.array_equal(obs0, env._obs())  # the table starts with the true values
    a0 = np.full(env.nu, 0.5)
    obs1, _, _, _ = env.step(a0)
    assert np.array_equal(env.last_action, np.zeros(env.nu))  # the boards had no targets yet
    assert np.array_equal(obs1[9:45], obs0[9:45]) and np.array_equal(obs1[45:57], a0)  # old leg values, own output
    assert not np.array_equal(obs1[0:6], obs0[0:6])  # the inertial unit is current
    env.step(np.zeros(env.nu))
    assert np.array_equal(env.last_action, a0)  # applied one step late


def test_state_round_trip_keeps_the_links():
    _, links = configs()
    a, b = WalkEnv(seed=2, config=links), WalkEnv(seed=9, config=links)
    rng = np.random.default_rng(0)
    for _ in range(30):
        a.step(rng.uniform(-1, 1, a.nu))
    b.set_state(a.get_state())
    assert np.array_equal(a.observe(), b.observe())
    act = rng.uniform(-1, 1, a.nu)
    assert np.array_equal(a.step(act)[0], b.step(act)[0])


def test_agrees_with_gals_runner():
    """With GAL_PATH set to a checkout of gal: the observations the policy is given and the errors are gal's."""
    gal_path = os.environ.get("GAL_PATH")
    if not gal_path:
        pytest.skip("GAL_PATH is not set")
    sys.path.insert(0, gal_path)
    from gal import erg_walk  # noqa: E402

    central, links = configs()
    for seed in (0, 1, 2):
        seen, lin, _ = run_links_env(links, seed, STEPS)
        policy = Recorder(61, 12)
        ep, _ = erg_walk.run_central(policy, central, erg_walk.Faults(), seed=seed, steps=STEPS)
        assert ep.steps == len(lin) and ep.lin_err == lin
        assert len(policy.seen) == len(seen) and all(torch.equal(x, y) for x, y in zip(policy.seen, seen))


def test_short_training_is_deterministic_resumes_and_can_be_evaluated(tmp_path):
    from erg.walk import evaluate
    small = ["--num-envs", "8", "--workers", "2", "--steps-per-env", "8", "--threads", "1", "--quiet", "--seed", "4"]
    once = train.main(["--out", str(tmp_path / "a"), "--updates", "4", *small, *arms.ALL["C0L"]])
    train.main(["--out", str(tmp_path / "b"), "--updates", "2", *small, *arms.ALL["C0L"]])
    resumed = train.main(["--out", str(tmp_path / "b"), "--updates", "4", "--resume", *small, *arms.ALL["C0L"]])
    assert once == resumed  # a stopped and resumed run ends with the same parameters as an uninterrupted one
    assert len(evaluate.evaluate(str(tmp_path / "a" / "last.pt"), seconds=1.0)["commands"]) == 8
