"""The Structure-Native form of the learning setup: per-leg models and a global model (Issue #228)."""

import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import torch

from erg import base_controller as bc
from erg import ppo
from erg.env import N_LEGS, OBS_SIZE
from erg.servo import ServoParams

ROOT = Path(__file__).resolve().parent.parent
COMMAND = (0.1, 0.0, 0.1)


def bits(x):
    return np.asarray(x, dtype=np.float64).view(np.uint64)


def trained_like(seed=0):
    """An agent with random weights in every last layer, as after training."""
    agent = ppo.Agent("snm")
    g = torch.Generator().manual_seed(seed)
    with torch.no_grad():
        for net in (agent.actor, agent.glob):
            net[-1].weight.normal_(generator=g).mul_(0.05)
    return agent


def test_every_model_fits_dynes_mlp_actor():
    agent = ppo.Agent("snm")
    sizes = [ppo.n_params(m) for m in (agent.actor, agent.summary, agent.glob)]
    assert sizes == [6582, 1156, 2512] and max(sizes) <= 8192


def test_untrained_model_is_the_base_controller():
    kw = dict(seed=3, seconds=1.0, window=0.4, servo=ServoParams(), randomize_servo=True)
    base = bc.run(COMMAND, **kw)
    pol = bc.run(COMMAND, adjust=ppo.PolicyAdjust(ppo.Agent("snm")), **kw)
    assert np.array_equal(bits(base.targets), bits(pol.targets))


def test_correction_is_zero_without_the_global_model_and_at_the_first_step():
    agent = trained_like()
    obs = torch.randn(3, N_LEGS, OBS_SIZE, dtype=torch.float64)
    prev = torch.randn(3, N_LEGS, OBS_SIZE, dtype=torch.float64)
    on, off = torch.ones(3, N_LEGS, 1, dtype=torch.float64), torch.zeros(3, N_LEGS, 1, dtype=torch.float64)
    assert agent.correction(prev, on).abs().sum() > 0
    assert not agent.correction(prev, off).any()
    # with no answer, a leg's adjustments do not depend on the other legs or on the step before
    a = agent.mean(torch.cat([obs, prev, off], -1))
    b = agent.mean(torch.cat([obs, torch.randn_like(prev), off], -1))
    assert torch.equal(a, b)
    first = ppo.snm_obs(obs[0].numpy(), None, global_present=True)
    assert not first[:, OBS_SIZE:].any()


def test_every_leg_is_reached_through_the_global_model_only():
    agent = trained_like()
    x = torch.randn(1, N_LEGS, ppo.SNM_OBS, dtype=torch.float64)
    x[..., -1] = 1.0
    x.requires_grad_(True)
    out = agent.mean(x)
    for i in range(N_LEGS):
        g = torch.autograd.grad(out[0, i].sum(), x, retain_graph=True)[0][0]
        now, before = g[:, :OBS_SIZE].abs().sum(-1), g[:, OBS_SIZE:2 * OBS_SIZE].abs().sum(-1)
        assert (now > 0).tolist() == [j == i for j in range(N_LEGS)]  # this step: its own observation only
        assert (before > 0).all()  # the step before: every leg's, through the summaries and the correction


def test_tokens_have_a_place_and_zero_tokens_are_the_blind_policy():
    agent = trained_like()
    with torch.no_grad():
        agent.glob[0].weight.normal_(generator=torch.Generator().manual_seed(1))
    x = torch.randn(2, N_LEGS, ppo.SNM_OBS, dtype=torch.float64)
    x[..., -1] = 1.0
    blind = agent.mean(x)
    zeros_g = torch.zeros(2, ppo.GLOBAL_PATCHES * ppo.TOKEN_VALUES, dtype=torch.float64)
    zeros_l = torch.zeros(2, N_LEGS, ppo.LEG_PATCHES * ppo.TOKEN_VALUES, dtype=torch.float64)
    assert torch.equal(agent.mean(x, zeros_g, zeros_l), blind)
    assert not torch.equal(agent.mean(x, zeros_g + 0.5, zeros_l), blind)
    assert not torch.equal(agent.mean(x, zeros_g, zeros_l + 0.5), blind)


def test_training_is_deterministic_and_uses_the_global_model():
    def run():
        cfg = ppo.Config(form="snm", n_envs=2, rollout=32, seed=5)
        agent, _ = ppo.train(cfg, 1024)
        return agent
    a, b = run(), run()
    assert all(torch.equal(p, q) for p, q in zip(a.parameters(), b.parameters()))
    assert a.glob[-1].weight.abs().sum() > 0  # the global model's last layer started at zero and was trained


def test_training_and_evaluation_give_the_same_targets():
    agent = trained_like(2)
    w = ppo.Worker(ppo.Config(form="snm", global_absent=0.0), 0)
    w.reset(seed=11, command=COMMAND)
    targets = []
    for _ in range(25):
        a = ppo.policy_action(agent, w.actor_obs())
        w.step(a)
        targets.append(w.targets.copy())
    r = bc.run(COMMAND, seed=11, seconds=25 * ppo.POLICY_PERIODS * bc.DT, window=0.4, servo=ServoParams(),
               randomize_servo=True, ramp=0.0, adjust=ppo.PolicyAdjust(agent))
    for j, t in enumerate(targets):
        assert np.array_equal(bits(t), bits(r.targets[ppo.POLICY_PERIODS * j + 1])), j


def test_pipeline_evaluates_with_and_without_the_global_model(tmp_path):
    out = tmp_path / "snm-1"
    subprocess.run([sys.executable, str(ROOT / "scripts" / "train.py"), "--form", "snm", "--steps", "512",
                    "--n-envs", "2", "--seed", "1", "--out", str(out)], check=True, cwd=ROOT, capture_output=True)
    info = json.loads((out / "run.json").read_text())
    assert (info["actor_parameters"], info["summary_parameters"], info["global_parameters"]) == (6582, 1156, 2512)
    sys.path.insert(0, str(ROOT / "scripts"))
    import evaluate_learning as ev
    for name in (str(out), str(out) + ev.NO_GLOBAL):
        row = ev.measure((name, (0.1, 0.0, 0.0), 900001))
        assert np.isfinite(row["forward"])
