"""The Gymnasium environment (Issue #192).

Pass criteria:
- Gymnasium's own environment checker passes for both forms;
- a zero action is the base controller alone, bit for bit the same joint targets as erg's trainer (erg.ppo.Worker);
- the same seed gives the same episode, bit for bit;
- an episode ends by `truncated` after 500 control periods when the robot does not fall.
"""

import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env

from erg import ppo
from erg.gym_env import ErgEnv

COMMAND = (0.1, 0.0, 0.0)


def bits(a):
    return np.ascontiguousarray(a, dtype=np.float64).view(np.uint64)


@pytest.mark.parametrize("form", ["split", "central"])
def test_gymnasium_checker(form):
    check_env(ErgEnv(form), skip_render_check=True)


@pytest.mark.parametrize("form", ["split", "central"])
def test_zero_action_matches_the_trainer(form):
    env = ErgEnv(form)
    obs, _ = env.reset(seed=7, options={"command": COMMAND})
    w = ppo.Worker(ppo.Config(form=form, servo="random"), 0)
    w.reset(seed=7, command=COMMAND)
    assert np.array_equal(bits(obs), bits(w.actor_obs()))
    zero = np.zeros(env.action_space.shape)
    for _ in range(20):
        obs, r, term, trunc, _ = env.step(zero)
        r2, fell = w.step(zero)
        assert np.array_equal(bits(env.worker.targets), bits(w.targets))
        assert np.array_equal(bits(obs), bits(w.actor_obs()))
        assert r == r2 and term == fell and not trunc


def test_same_seed_same_episode():
    rng = np.random.default_rng(3)
    actions = rng.uniform(-1.0, 1.0, (15, 4, 6))
    runs = []
    for _ in range(2):
        env = ErgEnv("split")
        obs, _ = env.reset(seed=11)
        out = [obs]
        for a in actions:
            out.append(env.step(a)[0])
        runs.append(np.array(out))
    assert np.array_equal(bits(runs[0]), bits(runs[1]))


def test_episode_is_truncated_after_ten_seconds():
    env = ErgEnv("central", servo="nominal")
    env.reset(seed=0, options={"command": (0.05, 0.0, 0.0)})
    zero = np.zeros(env.action_space.shape)
    for k in range(ppo.EPISODE_STEPS // ppo.POLICY_PERIODS):
        _, _, term, trunc, info = env.step(zero)
        if term:
            pytest.fail("the base controller fell at 0.05 m/s")
        if trunc:
            break
    assert trunc and info["steps"] == ppo.EPISODE_STEPS
