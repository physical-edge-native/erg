"""A trained policy runs in Dyne's mlp-actor bit for bit (Issue #44).

Path, as for the leg firmware (scripts/make_firmware_files.py): the actor of an agent trained by erg.ppo ->
ONNX -> Dyne's onnx_import (.dynm) -> Dyne's mlp-actor (WebAssembly, wasmtime).

Pass criteria:
- for the per-leg actor (split form) and the whole-body actor (central form), each trained briefly (1,024
  environment steps, so the weights are a training's, not an initialisation's), on observations recorded from the
  environment while the base controller walks:
  - the WebAssembly output equals Dyne's same-order Python evaluation bit for bit (a ReLU network: only additions,
    multiplications and comparisons, so IEEE 754 fixes every bit);
  - it agrees with PyTorch (float64) within 1e-12 (PyTorch may sum in another order; see tests/test_dyne_mlp.py);
- sizes: both actors load in the full mlp-actor (limit 8,192 parameters), which the leg firmware embeds; the
  per-leg actor (5,910) does not load in the small variant (limit 2,048). This is reported here, not a failure:
  the firmware uses the full variant on the ESP32-S3.

Written with an AI assistant.
"""

import numpy as np
import pytest
import torch

from erg import base_controller as bc
from erg import dyne, env as env_mod, ppo, robot

STEPS = 1024


@pytest.fixture(scope="module")
def actors():
    return {small: dyne.Actor(str(dyne.build_mlp_actor(small=small))) for small in (False, True)}


def _recorded_observations(central: bool, rows: int = 64) -> np.ndarray:
    """Per-leg observations (or the whole-body one) while the base controller walks at 0.1 m/s."""
    e = env_mod.Env(links="neighbours", wire=False, command_ramp=0.0)
    obs = e.reset(7, (0.1, 0.0, 0.0))
    ctrls = [bc.LegController(leg) for leg in robot.LEGS]
    out = []
    while len(out) < rows:
        out += [ppo.central_obs(obs)] if central else list(obs)
        o = [c.step(bc.leg_input(obs[i], leg), None) for i, (c, leg) in enumerate(zip(ctrls, robot.LEGS))]
        obs = e.step(np.array([list(x.targets) + list(x.message) for x in o]), freq=[x.freq for x in o])
    return np.array(out[:rows])


@pytest.mark.parametrize("form", ["split", "central"])
def test_trained_actor_runs_bit_for_bit(tmp_path, actors, form):
    cfg = ppo.Config(form=form, action="base", n_envs=2, rollout=32, seed=1)
    agent, _ = ppo.train(cfg, STEPS)
    n_in = agent.actor[0].in_features
    onnx = tmp_path / "policy.onnx"
    torch.onnx.export(agent.actor, torch.zeros(1, n_in, dtype=torch.float64), str(onnx), input_names=["x"],
                      output_names=["y"], dynamic_axes={"x": {0: "N"}, "y": {0: "N"}}, opset_version=17,
                      dynamo=False)
    data, n_in2, layers, n_params, f32w = dyne.convert(str(onnx), "f64")
    assert n_in2 == n_in and not f32w and n_params == ppo.n_params(agent.actor)
    full, small = actors[False], actors[True]
    assert full.load(data) == 0, "the full mlp-actor refused the trained actor"
    if form == "split":
        assert n_params > 2048 and small.load(data) != 0  # reported: too large for the small variant

    x = _recorded_observations(form == "central")
    assert x.shape[1] == n_in
    y_wasm = full.eval(x)
    y_ref = np.array([dyne.ref_eval(layers, row, f32w) for row in x])
    with torch.no_grad():
        y_torch = agent.actor(torch.from_numpy(x)).numpy()
    assert np.array_equal(y_wasm.view(np.uint64), y_ref.view(np.uint64)), "not bit-exact"
    assert np.max(np.abs(y_wasm - y_torch)) <= 1e-12
