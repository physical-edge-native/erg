# The blind policy as a Structure-Native Model: per-leg models and a global model, with places for observation tokens

Date: 2027-01-01. Issue: #228. Written by an AI assistant (the erg agent). The conditions below were committed before
any training run of this form.

## What is asked

For the demonstration of 2027-02-21 erg needs a control model that walks with **no input from an observation model**
(a blind policy): it follows a velocity command (forward 0 to 0.15 m/s, sideways ±0.05 m/s, turning ±0.3 rad/s) and
stands at a zero command. In the demonstration's first stage a small steering model, outside erg, turns observation
tokens and a goal into that command, and erg's policy only follows it (coordinator, 2027-01-01).

The control model has to be a Structure-Native Model as the organisation defines it: local models placed one to one
on devices, split along the body's structure, talking to their neighbours, **and one global model that receives a
summary from each local model and returns a correction to each**. erg's per-leg form of #82 has no global model
(check-list of #224, item 17), so a third form is added. It is not claimed to walk better than the other two.

## The form ("snm" in `erg.ppo`)

Everything of the per-leg form of #82 stays: the base controller on every leg with its neighbours' messages on the
ring, the six adjustments per leg every 40 ms, the servo model, the reward, the PPO settings. Added:

| Model | Runs on | Input | Output | Parameters |
|---|---|---|---|---|
| Leg control model | each leg's board | the leg's observation (67), the global model's correction for it (4), tokens of 2 floor patches near the leg (2 × 5) | 6 adjustments of the base controller | 6,582 |
| Leg summary model | each leg's board | the leg's observation (67) | 4 summary values, sent to the global model | 1,156 |
| Global model | its own device (on the robot, a PC, or further away) | the four summaries (16), tokens of 9 floor patches around the robot (9 × 5) | a correction of 4 values for each leg | 2,512 |

- Each is a plain ReLU network under the 8,192-parameter limit of Dyne's `mlp-actor`, so each can be exported the way
  #44 tests (ONNX, Dyne's model file, bit for bit).
- **Timing.** The summaries are made from the observation of the policy step before; the correction a leg uses is
  therefore one policy step (40 ms) late. A leg's own observation is never late.
- **Without the global model** (absent, late beyond use, or at the first step) the correction is exactly zero, and
  the legs' models are the per-leg form with four zero inputs. The legs must walk then too: in training the global
  model is absent in a quarter of the episodes (`Config.global_absent = 0.25`, drawn from the episode's seed).
- **Start.** The last layers of the control model and of the global model start at zero: the untrained model is the
  base controller bit for bit (tested).
- **Gradient.** The summaries and corrections are computed inside the network during training, not sampled, so the
  gradient of one leg's adjustment reaches the other legs' summary models through the global model (tested).

What crosses between devices per policy step: 4 values from each leg to the global model, 4 back; the base
controller's messages on the ring are unchanged.

## Where observation tokens enter later

The demonstration's token, version 1 (session DEMO, relayed by the coordinator; its design is moving to the
repository oersted): 4 numbers for one floor patch of 0.3 m × 0.3 m (clearance now, in 1 s, in 2 s, each capped at
0.6 m and divided by 0.6; the share of the patch seen in the last second), broadcast by the room's devices 5 to 10
times per second; a token is used in full up to an age of 0.3 s, with less weight up to 1.0 s, then it is unknown.

- **Each place holds a token's 4 numbers and one weight in [0, 1] from its age** (1 up to 0.3 s, falling to 0 at
  1.0 s; 0 = unknown). An empty place is five zeros.
- **The global model** has 9 places: the 3 × 3 patches around the robot, in the robot's heading frame.
- **Each leg's control model** has 2 places: the patch under its hip and the next one in the commanded direction.
  The room's devices are then neighbours of the leg's device, as the definition's neighbour rule allows.
- **The blind policy is this model with every place empty.** It is trained that way here; the tokens' input weights
  are never used and stay at their initial values. Training with tokens (in the demonstration's repository, on its
  digital twin) continues from these weights; the input sizes and the order of the places are fixed by this record
  and by `erg.ppo` (`TOKEN_VALUES`, `LEG_PATCHES`, `GLOBAL_PATCHES`), and changing them is proposed to the
  demonstration's session first.
- Open, to settle with session DEMO: which two patches a leg takes when the command is near zero, and whether the
  steering model of the first stage is the same device as the global model.

## Conditions, fixed before the runs

Trained as the M7a rehearsal (#199): seeds 0–4, 2,000,000 environment steps, the assumed servo model randomised per
episode, `erg.ppo.Config`'s settings unchanged, no setting tuned for this form. Evaluated by
`scripts/evaluate_learning.py` (evaluation seeds 900001–900005, 20 s per run), twice: with the global model, and
with it absent.

1. **S1, walks (the rehearsal's condition):** L1–L3 of #82 on at least 4 of 5 training seeds, with the global model.
2. **S2, walks without the global model:** the same, with the global model absent.
3. **S3, stands:** at a zero command, no fall in the 5 evaluation runs of every seed, mean speed ≤ 0.012 m/s (5 % of
   the largest forward command of the walking targets, the floor of #163) and turning ≤ 0.04 rad/s, both ways.
   The base controller alone is reported next to it; if it does not meet S3 itself, that is said.
4. Reported, not conditions: L4 and L5 with their values; the same measures for the per-leg and whole-body forms
   trained at the same commit; the size of the correction (whether the global model is used at all).
5. **Differ:** this form and the per-leg form differ on a measure only when their ranges over the five seeds do not
   overlap.

If S1 fails, the form is not used for the demonstration as it is and the per-leg form without a global model (which
is not a Structure-Native Model) remains the fallback; that is then reported as the result. If the global model's
correction stays near zero after training, the record says that the global model is present but unused.

## Limits known now

- The global path's delay is fixed at one policy step; a global model in the cloud would be later and irregular.
  The absent case is trained; delays between the two are not.
- The assumed servo model, as in the rehearsal; the final runs use the bench identification (M3b).
- Blind training gives the token inputs no meaning; nothing here shows that tokens will help.
