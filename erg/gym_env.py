"""A Gymnasium environment for training erg's policies (Issue #192).

Gymnasium is the common Python interface for reinforcement-learning environments. `ErgEnv` runs exactly the training
step of erg's own trainer (`erg.ppo.Worker`, action "base"). The base controller walks each leg, a policy adjusts it
(gait frequency, foot placement, step height, two gains), the servo model drives the joints in MuJoCo, and one policy
step lasts two control periods of 20 ms. Both forms of the comparison are offered:

- ``form="split"``: one policy per leg. The observation is (4, OBS_SIZE), one row per leg in the order of
  `erg.robot.LEGS`: the leg's own sensors, the messages from its neighbouring legs and the command. A per-leg policy
  maps each row to that leg's six adjustments.
- ``form="central"``: one policy for the whole body. The observation is (CENTRAL_OBS_SIZE,): every leg's sensors and
  gait phase, then the command.

In both forms the action is (4, 6): each leg's adjustments in [-1, 1] (`erg.base_controller.adjust_from_action`); a
zero action is the base controller alone. The reward is erg's own (`erg.reward`). Change it with an ordinary
`gymnasium.Wrapper` around this environment. The sensor set and the servo model are fixed, so that a policy trained
here stays comparable with erg's and can run on the robot (`docs/design/2026-12-19-build-train-develop.md`).

An episode ends with ``terminated`` when the robot falls, and with ``truncated`` after 10 s (500 control periods).
``reset(seed=...)`` fixes the episode (reset noise, randomised servo and command); ``options={"command": (vx, vy,
yaw rate)}`` sets the command instead of drawing it.

Written with an AI assistant.
"""

from __future__ import annotations

import gymnasium as gym
import numpy as np

from erg import base_controller as bc
from erg import ppo
from erg.env import CENTRAL_OBS_SIZE, N_LEGS, OBS_SIZE

FORMS = ("split", "central")


class ErgEnv(gym.Env):
    """erg's walking task with the base controller under a policy, as a Gymnasium environment."""

    metadata = {"render_modes": []}

    def __init__(self, form: str = "split", servo: str = "random", links: str = "neighbours", loss: float = 0.0):
        """`form`: "split" (one policy per leg) or "central" (one policy for the whole body). `servo`: "random" (the
        servo model randomised per episode, as in erg's training), "nominal" or "none" (the model's position
        actuators). `links` and `loss`: the messages between legs ("none", "neighbours", "all") and their loss."""
        if form not in FORMS:
            raise ValueError(form)
        self.form = form
        self.cfg = ppo.Config(form=form, action="base", servo=servo, links=links, loss=loss)
        self.worker = ppo.Worker(self.cfg, 0)
        shape = (N_LEGS, OBS_SIZE) if form == "split" else (CENTRAL_OBS_SIZE,)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=shape, dtype=np.float64)
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(N_LEGS, bc.N_ADJUST), dtype=np.float64)

    def _obs(self) -> np.ndarray:
        return np.array(self.worker.actor_obs(), dtype=np.float64)

    def _info(self) -> dict:
        return {"command": np.array(self.worker.env.command, dtype=np.float64), "steps": self.worker.steps}

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        if seed is None:
            seed = int(self.np_random.integers(0, 2**31 - 1))
        command = None if not options else options.get("command")
        self.worker.reset(seed=seed, command=command)
        return self._obs(), self._info()

    def step(self, action):
        reward, fell = self.worker.step(np.asarray(action, dtype=np.float64))
        truncated = not fell and self.worker.steps >= ppo.EPISODE_STEPS
        return self._obs(), float(reward), bool(fell), bool(truncated), self._info()
