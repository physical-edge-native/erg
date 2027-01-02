"""The walking task copied from gauss and the switches of the ablation study (Issue #226)."""

import json

import numpy as np
import pytest
import torch

from erg.walk import arms, evaluate, train
from erg.walk.env import CONFIG, DIAGONAL, LEG_OBS, NEIGHBOURS, OWN_OBS, ROBOT_CONFIG, WalkEnv

BASE = {**CONFIG, **ROBOT_CONFIG["erg"], "obs_foot_contact": True}


def model(argv):
    _, hp, env_cfg = train.settings(["--out", "x", *argv])
    env = WalkEnv(0, 0, env_cfg)
    return train.make_model(hp, env_cfg, env.obs_dim, env.act_dim, env.critic_dim), env


def test_default_sizes_are_those_of_gauss():
    central, env = model(arms.ARMS["C0"])
    assert (env.obs_dim, env.act_dim) == (61, 12)
    assert central.sizes()["robot_distinct_params"] == 57_804
    split, env = model(arms.ARMS["P0"])
    assert (env.critic_dim, env.leg_obs, env.act_dim) == (61, LEG_OBS, 28) and LEG_OBS == 36
    assert split.sizes()["per_leg_params"] == 2_471
    assert model(["--form", "split", "--hidden", "16,16"])[0].sizes()["per_leg_params"] == 983
    assert train.n_params(split.critic) == train.n_params(central.critic)  # the same critic


def test_neighbours_are_the_ring_and_the_diagonal_is_the_fourth_leg():
    for i in range(4):
        assert sorted([i, *NEIGHBOURS[i], DIAGONAL[i]]) == [0, 1, 2, 3]
        assert all(i in NEIGHBOURS[j] for j in NEIGHBOURS[i])


@pytest.mark.parametrize("change, leg_obs", [({}, 36), ({"links": "all"}, 41), ({"leg_sees": "whole"}, 97),
                                              ({"prev_obs": True}, 62)])
def test_each_setting_changes_only_the_legs_observation(change, leg_obs):
    ref = WalkEnv(3, 0, {**BASE, "form": "split"})
    env = WalkEnv(3, 0, {**BASE, "form": "split", **change})
    assert env.leg_obs == leg_obs and env.critic_dim == ref.critic_dim
    rng = np.random.default_rng(0)
    o_ref, o = ref.reset(), env.reset()
    for _ in range(20):
        a = rng.normal(0, 0.3, ref.act_dim)
        (o_ref, r_ref, d_ref, _), (o, r, d, _) = ref.step(a), env.step(a)
        assert r == r_ref and d == d_ref  # the same physics and reward
        assert np.array_equal(o[:61], o_ref[:61])  # the same whole-body observation
        legs, legs_ref = o[61:].reshape(4, -1), o_ref[61:].reshape(4, -1)
        assert np.array_equal(legs[:, :36], legs_ref)  # own values and the two neighbours' messages unchanged
    if change.get("leg_sees") == "whole":
        assert np.array_equal(legs[:, 36:], np.tile(o[:61], (4, 1)))
    if change.get("links") == "all":  # the third slot holds the diagonal leg's foot contact of the step before
        assert set(np.unique(legs[:, 36])) <= {0.0, 1.0}


def test_previous_values_are_the_own_values_of_the_step_before():
    env = WalkEnv(1, 0, {**BASE, "form": "split", "prev_obs": True})
    o = env.reset()
    assert not o[61:].reshape(4, -1)[:, -OWN_OBS:].any()  # zeros after a reset
    for _ in range(5):
        before = o[61:].reshape(4, -1)[:, :OWN_OBS]
        o = env.step(np.zeros(env.act_dim))[0]
        assert np.array_equal(o[61:].reshape(4, -1)[:, -OWN_OBS:], before)


def reach(argv):
    """reach[i, j]: whether leg i's joint targets depend on leg j's observation (through the network)."""
    torch.manual_seed(0)
    net, env = model(argv)
    obs = torch.randn(1, env.obs_dim, requires_grad=True)
    out = net.mean(obs).reshape(4, 3)
    r = np.zeros((4, 4), bool)
    for i in range(4):
        g = torch.autograd.grad(out[i].sum(), obs, retain_graph=True)[0][0, env.critic_dim:].reshape(4, -1)
        r[i] = g.abs().sum(-1) > 0
    return r


def test_which_legs_reach_which_inside_the_network():
    ring = np.eye(4, dtype=bool)
    for i in range(4):
        ring[i, NEIGHBOURS[i]] = True
    assert np.array_equal(reach(arms.ARMS["N1"]), ring)  # one exchange on the ring: not the diagonal leg
    for arm in ("N2", "N4", "ND", "NG", "R"):  # more exchanges, the diagonal link or the global model reach it
        assert reach(arms.ARMS[arm]).all(), arm


def test_global_model_is_its_own_device():
    s = model(arms.ARMS["NG"])[0].sizes()
    assert s["devices"] == 5 and s["global_params"] == 1_072 and s["per_leg_params"] < 8_192
    assert model(arms.ARMS["R"])[0].sizes()["per_leg_params"] < 8_192  # fits Dyne's full mlp-actor


def test_q_needs_the_bounds_held_for_twenty_updates():
    good = {"lin_vel_err": 0.03, "yaw_rate_err": 0.2, "fall_rate": None}
    bad = {"lin_vel_err": 0.04, "yaw_rate_err": 0.2, "fall_rate": 0.0}
    log = [{**(bad if u in (5, 30) else good), "update": u, "env_steps": u * 100} for u in range(1, 60)]
    assert arms.q_reached(log) == {"update": 6, "env_steps": 600}
    assert arms.q_reached(log[:24]) is None
    assert arms.q_reached(log, upto_steps=2400) is None


@pytest.mark.parametrize("arm", ["C0", "P0", "R"])
def test_short_training_is_deterministic_and_can_be_evaluated(arm, tmp_path):
    small = ["--updates", "2", "--num-envs", "8", "--workers", "2", "--steps-per-env", "8", "--threads", "1", "--quiet"]
    digests = [train.main(["--out", str(tmp_path / f"{k}"), "--seed", "4", *small, *arms.ARMS[arm]]) for k in (0, 1)]
    assert digests[0] == digests[1]
    res = evaluate.evaluate(str(tmp_path / "0" / "last.pt"), seconds=1.0)
    assert len(res["commands"]) == 8 and set(res["commands"][2]["contacts"]) == {"FL", "FR", "RR", "RL"}
    log = [json.loads(x) for x in (tmp_path / "0" / "log.jsonl").read_text().splitlines()]
    assert len(log) == 2 and "tracking_lin_vel" in log[0]["reward_terms_per_step"]


def test_report_reads_result_lines(tmp_path, capsys):
    import subprocess
    import sys
    from pathlib import Path
    root = Path(__file__).resolve().parent.parent
    small = dict(base_steps=128, extra=["--num-envs", "8", "--workers", "2", "--steps-per-env", "8", "--threads", "1"])
    rows = arms.run("P0", 0, str(tmp_path), stages=(1, 2), **small) + arms.run("NG", 0, str(tmp_path), **small)
    assert [r["env_steps"] for r in rows] == [128, 256, 128] and rows[0]["q"] is None
    out = capsys.readouterr().out
    (tmp_path / "r.jsonl").write_text(out)
    done = subprocess.run([sys.executable, str(root / "scripts" / "walk_ablation_report.py"), str(tmp_path / "r.jsonl"),
                           "--svg", str(tmp_path / "c.svg")], capture_output=True, text=True, check=True)
    assert "| P0 | 0 M | 2,471 | 1 | 0 of 1 | 0 of 1 | 0 of 1 |" in done.stdout and "2,764 (1,072)" in done.stdout
    assert (tmp_path / "c.svg").read_text().startswith("<svg")


def test_contact_only_diagnostic_sends_no_learned_values(tmp_path):
    xw, env = model(arms.DIAGNOSTICS["XW"])
    w256 = model(arms.ARMS["W256"])[0]
    obs = torch.zeros(3, env.obs_dim)
    assert xw.mean(obs).shape == (3, 12) and w256.mean(obs).shape == (3, 28)  # joint targets only are sampled
    sent = xw.to_env(torch.ones(3, 12)).reshape(3, 4, 7)
    assert (sent[..., :3] == 1).all() and (sent[..., 3:] == 0).all()  # receivers read zeros for the learned values
    assert not set(arms.DIAGNOSTICS) & set(arms.ARMS)
    small = ["--updates", "2", "--num-envs", "8", "--workers", "2", "--steps-per-env", "8", "--threads", "1", "--quiet"]
    train.main(["--out", str(tmp_path / "x"), "--seed", "4", *small, *arms.DIAGNOSTICS["XP"]])
    assert len(evaluate.evaluate(str(tmp_path / "x" / "last.pt"), seconds=1.0)["commands"]) == 8
