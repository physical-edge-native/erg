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
- The tokens reach the robot in the `tokens` message (type 0x21) proposed in #232; the weight is computed by the
  receiver from the message's age field and its own clock.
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

## Results (2027-01-01)

Nothing in the conditions above was changed after the runs. Trained and evaluated on the cloud session's own machine
(four CPU threads, one thread per run) at erg `43a7e05`: `scripts/train.py --form {snm,split,central} --seed {0..4}
--steps 2000000`, then `scripts/evaluate_learning.py` on the fifteen runs. 2,000,896 environment steps per run, 50 to
60 minutes each with four runs at a time. Simulation only, with the **assumed** servo model; weights are not
committed. The per-leg and whole-body runs are new runs at this commit, not the rehearsal's of #199.

| Form | L1–L3 (walks) | L4 (smoothness) | L5 (torque) | Tracking error | Torque p95 at 0.1 m/s | At a zero command: falls; speed; turning |
|---|---|---|---|---|---|---|
| Base controller alone | pass | pass | fail | 0.047 | 0.57–0.72 | 0; ≤ 0.002 m/s; ≤ 0.033 rad/s |
| Structure-Native | **5 of 5** | 3 of 5 | 0 of 5 | 0.022–0.030 | 0.46–0.73 | 0; ≤ 0.003; ≤ 0.031 |
| Structure-Native, global model absent | **5 of 5** | 2 of 5 | 0 of 5 | 0.019–0.038 | 0.47–0.72 | 0; ≤ 0.003; ≤ 0.038 |
| Per-leg (no global model) | 5 of 5 | 4 of 5 | 0 of 5 | 0.021–0.036 | 0.45–0.78 | 0; ≤ 0.004; ≤ 0.036 |
| Whole-body | 5 of 5 | 4 of 5 | 0 of 5 | 0.021–0.031 | 0.47–0.67 | 0; ≤ 0.003; ≤ 0.019 |

Ranges are over the five training seeds (and, for torque, their five evaluation seeds).

- **S1 (walks): met**, 5 of 5 seeds.
- **S2 (walks without the global model): met**, 5 of 5 seeds.
- **S3 (stands at a zero command): met** by every seed, both ways: no fall, speed at most 0.003 m/s (bound 0.012),
  turning at most 0.038 rad/s (bound 0.04; the margin is small). The base controller alone meets it too.
- **No difference is shown** between the Structure-Native form and the per-leg form, or the whole-body form, on any
  measure: every range overlaps. The global model does not make the robot walk better here, and was not expected to
  on flat ground with nothing to tell the legs that they cannot sense themselves.
- **L4 fails on two of the five Structure-Native seeds** (0 and 3) and on three with the global model absent; the
  per-leg and whole-body forms fail it on one seed each. With five seeds this is not a difference by the rule above,
  but it is the measure to watch in the final runs.
- **L5 fails for every policy of every form and for the base controller alone**, as in the rehearsal; the assumed
  servo values remain the main suspect (M3b).
- **Is the global model used?** Yes, a little: along one evaluation run (command (0.1, 0, 0.3), evaluation seed
  900001, seeds 0–3) the mean size of its correction is 0.37–0.58, and switching it off changes the adjustments by
  0.02–0.04 of their unit range on average (the action noise at the end of training is about 0.12).

What this gives the demonstration: a blind policy that is a Structure-Native Model by the definition, follows the
commands of the first stage in simulation, stands at zero, and keeps walking when the global model is absent. What
it does not give: any evidence yet that the global model or the tokens help; the real servo; the real robot.

## Stop and start on command at 0.10 m/s (2027-01-01, coordinator's request)

The demonstration walks at 0.10 m/s and has to stop on command and start again. `scripts/stop_start.py` holds the
schedule (walk 8 s, zero command for 4 s given at once, walk again for 8 s) and the checks T1–T4, committed before
its first run (`2e93e4b` on this branch: "Stop and start on command at 0.10 m/s"). Run on the fifteen policies above
and the base controller alone, five evaluation seeds each. The policies never saw a command change within an episode
in training.

| Form | T1 no fall | T2 speed at rest ≤ 0.0115 m/s | T3 walks again within 20 % | T4 smoothness ≤ 1.2 × base | Distance moved between the stop command and the restart (4 s) | Speed at rest (mean of the speed's size over 10–12 s) |
|---|---|---|---|---|---|---|
| Base controller alone | pass | **fail** | pass | (1.0) | 0.018–0.080 m | 0.021–0.061 m/s |
| Structure-Native | 5 of 5 | **0 of 5** | 5 of 5 | 3 of 5 | 0.031–0.085 m | 0.014–0.044 |
| Structure-Native, global model absent | 5 of 5 | **0 of 5** | 5 of 5 | 4 of 5 | 0.038–0.084 m | 0.013–0.034 |
| Per-leg | 5 of 5 | **0 of 5** | 5 of 5 | 3 of 5 | 0.032–0.094 m | 0.018–0.051 |
| Whole-body | 5 of 5 | **0 of 5** | 5 of 5 | 5 of 5 | 0.029–0.081 m | 0.014–0.044 |

- **No fall in any of the 105 runs; every policy walks again** at 0.099–0.107 m/s, within 1.0 to 3.0 s of the
  start command (speed averaged over 1 s).
- **T2 fails for every form and for the base controller alone.** At a zero command the base controller keeps
  stepping in place, and the torso sways: the size of its velocity stays at 0.013–0.061 m/s although the robot does
  not travel. T2 as written measures that sway, not travel. It is reported as failed; whether "stopped" should mean
  "does not travel" (which S3 above measures with the mean velocity, and which is met) or "stands without stepping"
  (which needs a standing mode in the base controller, a change to #71's controller) is a question for the
  demonstration.
- **Stopping distance from 0.10 m/s: at most 0.085 m** for the Structure-Native form (25 runs; 0.094 m over all
  forms), measured as the distance between the position at the stop command and the position 4 s later.
- **T4** fails on two Structure-Native seeds (0 and 3, the seeds that fail L4), two per-leg seeds and no whole-body
  seed; no difference by the five-seed rule.
