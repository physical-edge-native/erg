# erg as a robot others can build, train and develop on

Date: 2026-12-19. Issue: #190. Decided by the maintainer on 2026-12-19 (relayed by the coordinating agent). This
record was written by an AI assistant (Claude Code).

## Decision

erg's aim has always included a robot that other people can develop on; this record writes it down. Next to the
comparison of split and central control ([scope record](2026-11-24-scope.md)), erg aims at three things:

1. **Others can build the same robot.** The design is open hardware: everything needed to build it is in this
   repository.
2. **Users can train their own policies freely**, with reinforcement learning, on CPUs, in the same simulation erg
   uses.
3. **erg has a software development kit (SDK)** for developers who want to command the robot, read its state, load
   their own policies or add a payload.

**Constraint:** the body is not changed for these aims. The frame, the torso and the layout of the electronics stay
as designed for the comparison.

## Plan by layer

### Build

- The CAD scripts (`erg/cad_leg.py`, `erg/cad_l1.py`; STEP and STL export by `scripts/export_leg.py` and
  `scripts/export_frame.py`).
- The parts list without prices ([parts-list record](2026-11-25-parts-list.md), `hardware/bom.csv`).
- The wiring without solder (#112, #126).
- The assembly procedure of #115, rewritten as an English **build guide**.
- **Printing by an online printing service is the default** (the maintainer's decision of 2026-12-18, #104).

### Train

- A documented training interface over `erg.env.Env`: a wrapper compatible with Gymnasium (the common Python
  interface for reinforcement-learning environments), for both forms:
  - per-leg, one policy per leg with messages between neighbouring legs;
  - whole-body, one policy that sees the whole body.
- **What users may change:** the reward, the network and the training settings.
- **What they may not change:** the sensor set (joint angles, IMU, foot contact) and the servo model, so that
  policies stay comparable and run on the built robot.
- **The export path:** ONNX, then Dyne's `.dynm` model file, then Dyne's `mlp-actor`. The acceptance test is the
  bit-exact check between the PC and the microcontroller.
- **Limits, stated in the documentation:**
  - a per-leg policy has at most 8,192 parameters, to run on a leg's board (the limit of the full `mlp-actor`);
  - a whole-body policy runs on the PC or on a head board, and reaches the legs over the radio.

### SDK

1. **A message spec for commands and telemetry**, versioned. It covers velocity commands, modes, stop, alive
   messages and sequence numbers. Version 1 is written down in [2026-12-23-command-and-telemetry-messages.md](2026-12-23-command-and-telemetry-messages.md) (#194).
2. **A Python client library for the PC** that speaks that spec.
3. **A policy package format:** the model file, the specification of its observations and actions, and a version.
4. **A head payload interface:**
   - 5 V at 2 A;
   - the head joins the legs' ESP-NOW broadcast (ESP-NOW is the ESP32's direct radio link);
   - its values enter the policy as extra observations.
5. **A safety layer in the leg firmware that user code cannot bypass:** the stop loop, joint and torque limits, and
   ramps.

Later candidates, not planned yet:
- user components in WebAssembly on the leg boards, through Dyne's component interface;
- a ROS 2 bridge on the PC (ROS 2 is the common robot software framework).

## Order of work

Decided by the coordinating agent (2026-12-19):

1. **First:** the must items for 2027-02-21 (#109, option A).
   - Both learned forms walk in the simulator with the servo model identified on the bench.
   - One leg's motion is checked on the parts.
2. **Before the feature freeze at the end of January, and only these:**
   - this record;
   - the message spec, as a document;
   - the Gymnasium-compatible wrapper, with a test.
3. **After 2027-02-21, each as its own issue:**
   - the build guide;
   - the client library;
   - the policy package format;
   - the safety layer of the firmware.

The README's status and opening are not changed by this record; that wording goes through the maintainer's
confirmation (pena-meta decision of 2026-12-18 on public wording).

## Other options considered

- **Keep erg a comparison only.** Simpler, but other people could not repeat the comparison on their own robot. It
  would also leave out what the maintainer meant erg to be.
- **Change the body to make development easier** (more room, standard mounts). Not taken: the body is designed for
  the comparison and the February build, and changing it now would delay both.

## Training interface: first version (2026-12-22, #192)

`erg/gym_env.py` gives `ErgEnv`, a Gymnasium environment (install with `uv sync --extra train`; the development
setup includes it). It runs the same step as erg's trainer (`erg.ppo.Worker`) and offers both forms:
- `form="split"`: observations (4, OBS_SIZE), one row per leg;
- `form="central"`: observations (CENTRAL_OBS_SIZE,) for the whole body.

The action is each leg's six adjustments of the base controller, (4, 6) in [-1, 1]. To change the reward, wrap the
environment in a `gymnasium.Wrapper`; the observations and the servo model are fixed.

```python
from erg.gym_env import ErgEnv

env = ErgEnv(form="split")
obs, info = env.reset(seed=0, options={"command": (0.1, 0.0, 0.0)})
obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
```

`tests/test_gym_env.py` checks:
- Gymnasium's environment checker passes for both forms;
- a zero action equals erg's trainer bit for bit;
- a seed fixes the episode;
- episodes are truncated after 10 s.
