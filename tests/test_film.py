"""The film's training conditions and the stop-start check with lost and delayed messages (Issue #260)."""

import sys
from pathlib import Path

import numpy as np
import torch

from erg import base_controller as bc
from erg import ppo

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))


def test_film_is_off_by_default_and_needs_the_base_action():
    assert ppo.Config().film is False
    try:
        ppo.Config(action="gait", film=True)
    except ValueError:
        pass
    else:
        raise AssertionError("film with the gait action was accepted")


def test_film_commands_are_in_range_and_half_of_the_episodes_stop():
    w = ppo.Worker(ppo.Config(form="split", film=True, seed=3), 0)
    stops = 0
    for _ in range(40):
        w.reset()
        assert (w.walk_command >= ppo.FILM_COMMAND_LOW).all() and (w.walk_command <= ppo.FILM_COMMAND_HIGH).all()
        if w.stop is not None:
            stops += 1
            k0, k1 = w.stop
            assert 2.0 <= k0 * bc.DT <= 5.0 and 1.5 <= (k1 - k0) * bc.DT <= 3.0
    assert 10 <= stops <= 30
    assert ppo.Worker(ppo.Config(form="split", seed=3), 0).stop is None  # not without the option


def test_legs_stand_still_during_a_stop_and_walk_again_after_it():
    w = ppo.Worker(ppo.Config(form="split", film=True, seed=3), 0)
    while w.stop is None or w.walk_command[0] < 0.05:
        w.reset()
    k0, k1 = w.stop
    zero = np.zeros(ppo.N_LEGS * bc.N_ADJUST)
    at, targets = [], []
    while w.steps < k1 + 50:
        w.step(zero)  # one policy step: two control periods
        at.append(w.steps)
        targets.append(w.targets.copy())
    at, targets = np.array(at), np.array(targets)
    held = targets[(at > k0 + 40) & (at < k1)]  # after the legs have finished their steps (N2 of #254: within 0.5 s)
    assert len(held) > 5 and np.abs(np.diff(held, axis=0)).max() == 0.0
    assert np.abs(np.diff(targets[at > k1 + 10], axis=0)).max() > 0.0  # stepping again
    assert (w.env.command == w.walk_command).all()


def test_film_training_is_deterministic():
    def run():
        agent, _ = ppo.train(ppo.Config(form="snm", film=True, n_envs=2, rollout=32, seed=5), 1024)
        return agent
    a, b = run(), run()
    assert all(torch.equal(p, q) for p, q in zip(a.parameters(), b.parameters()))


def test_stop_start_runs_with_lost_and_delayed_messages():
    import stop_start
    clean = stop_start.measure((None, 900001, True, 0.0, (0.0, 0, 0)))
    lossy = stop_start.measure((None, 900001, True, 0.0, (0.3, 40_000, 10_000)))
    assert not clean["fell"] and clean["stopped_speed"] <= stop_start.STOP_SPEED
    assert lossy["second_difference"] != clean["second_difference"]  # the network setting reaches the legs


def test_film_report_applies_the_written_rule():
    import film_report as fr
    walk_row = lambda p, c, v, fell=False: {"policy": p, "command": list(c), "seed": 1, "forward": v[0],  # noqa: E731
                                            "sideways": v[1], "yaw_rate": v[2], "fell": fell}
    stop_row = lambda p, **k: {"policy": p, "seed": 1, "fell": False, "stopped_speed": 0.001,  # noqa: E731
                               "stop_distance": 0.01, "restart_forward": 0.1, "restart_time": 1.0,
                               "second_difference": 0.006, **k}
    names = [f"runs/snm-{i}" for i in range(5)]
    walk = {"rows": [walk_row(n, c, c) for n in names + ["base"] for c in fr.FILM_COMMANDS + [(0.0, 0.0, 0.0)]]}
    walk["rows"] += [walk_row(n + "|no-global", c, c) for n in names for c in fr.FILM_COMMANDS]
    stops = {"network": {"loss": 0.0}, "pushed": [],
             "rows": [stop_row(n) for n in names + ["base"] + [n + "|no-global" for n in names]]}
    out = fr.report(walk, [stops], [])
    assert out["arms"] == {"snm": {"seeds": 5, "qualify": 5, "arm_qualifies": True}}
    stops["rows"][0]["stop_distance"] = 0.03  # one seed stops too far: 4 of 5 still qualify
    stops["rows"][7]["fell"] = True  # another seed falls with its global model absent: 3 of 5 qualify
    out = fr.report(walk, [stops], [])
    assert out["policies"]["runs/snm-0"]["stops"][0]["pass"]["F3"] is False
    assert out["policies"]["runs/snm-1"]["no_global_F1"] is False
    assert out["arms"]["snm"] == {"seeds": 5, "qualify": 3, "arm_qualifies": False}


def test_round_two_options_are_off_by_default_and_deterministic():
    """#266: the yaw integral and the penalty on the joint targets' second difference."""
    cfg = ppo.Config()
    assert cfg.yaw_integral == 0.0 and cfg.target_smooth == 0.0
    kw = dict(form="split", film=True, n_envs=2, rollout=4, seed=3)
    a, _ = ppo.train(ppo.Config(**kw), 16)
    b, _ = ppo.train(ppo.Config(**kw, yaw_integral=0.5, target_smooth=50.0), 16)
    c, _ = ppo.train(ppo.Config(**kw, yaw_integral=0.5, target_smooth=50.0), 16)
    pa, pb, pc = (np.concatenate([p.detach().numpy().ravel() for p in x.parameters()]) for x in (a, b, c))
    assert np.array_equal(pb, pc)
    assert not np.array_equal(pa, pb)


def test_target_smooth_lowers_the_reward():
    rewards = []
    for w in (0.0, 50.0):
        worker = ppo.Worker(ppo.Config(form="split", film=True, target_smooth=w), 0)
        worker.reset(11)
        rewards.append(sum(worker.step(np.zeros((4, 6)))[0] for _ in range(6)))
    assert rewards[1] < rewards[0]
