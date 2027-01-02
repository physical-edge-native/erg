# Why the per-leg policy failed where the whole-body policy walked: the 32-item check-list

Date: 2027-01-01. Issue: #224. Written by an AI assistant (the erg agent), at the maintainer's request, **before any
training code was changed**. The 32 questions are the maintainer's; the answers are read from the code and the records
at the commits named below. Nothing here was measured anew. "Not recorded" means that neither the code nor a record
answers the question.

## 1. Which result "5 of 5 against 0" is

**It is not a result of erg's own training code.** It is the result of gauss (the sister repository that compares the
two forms as model architectures), run on erg's robot model. erg's own records show no run in which the whole-body
form succeeds and the per-leg form fails.

### gauss, on erg's MuJoCo model at erg `7c2f070` (gauss `main` at `bf0c83b`)

| | (a) gait learned from scratch | (b) with a base gait |
|---|---|---|
| Record in gauss | `docs/records/2026-12-04-erg-central-and-q.md`, `docs/records/2026-12-11-erg-split-no-gait.md` | `docs/records/2026-12-13-effect-study-control-results.md` |
| Action | joint target = standing pose + 0.25 rad × action; nothing classical | the same + a trot stepping in place (erg's base gait of that commit) |
| Whole-body form | 256-128-64, **5 of 5** seeds (0–4) reach Q, after 6.9–15.5 M steps | 256-128-64: **5 of 5** (seeds 0–4); 512-256-128: 1 of 5 |
| Per-leg form | **0 of 5**: 3 seeds (0–2) at 16 × 16 and 2 seeds (0–1) at 32 × 32; every run stands still | 32 × 32: **0 of 5**; 64 × 64: **0 of 5** (seeds 0–4); the robot walks, but does not hold Q |
| Budget | 20 M environment steps per run | 20 M |
| Training code | gauss `81fcedf` (whole-body), `b18b9b0` and `b423ccb` (per-leg) | gauss `c3dd4cd`, `205fc64`, `928bcba` |

**Definition of success (Q)**, the same in (a) and (b): on the **training** metrics (with exploration noise), linear
velocity error ≤ 0.035 m/s, yaw-rate error ≤ 0.22 rad/s and fall rate ≤ 0.05, held for 20 consecutive updates
(about 0.25 M steps). The bounds were set from the whole-body runs of (a) themselves. It is not a separate evaluation
of the trained policy.

Note on the "5" of the per-leg form in (a): it is 3 + 2 seeds at two different widths; no width had five seeds.

### erg's own records (`docs/design/2026-11-26-training.md`, `docs/design/2026-11-27-learning-setup.md`)

| Run | Action | Seeds, budget | Whole-body | Per-leg |
|---|---|---|---|---|
| Pilots 1–3 (#42, #49) | joint targets all learned | 1 seed, 2 M | not run | does not walk |
| Pilot 4 (#51) | corrections to a gait stepping in place | 1 seed, 2 M | does not walk | does not walk |
| Pilot 5b (#51) | corrections to a trot | 1 seed, 2 M | walks | walks |
| #82, #86, #94 | adjustments of the base controller | 3 seeds, 1 M | L1–L3 pass | L1–L3 pass (one turn just outside in two of the four trainings) |
| M7a rehearsal (#199), Actions run 51443402688 at erg `178bcec` | adjustments of the base controller | seeds 0–4, 2 M | L1–L3 on **5 of 5** | L1–L3 on **5 of 5**; L4 (smoothness) on 3 of 5 against 5 of 5 |

(L1: forward speed within ±20 %; L2: turning within ±30 %; L3: no fall in 25 runs of 20 s; evaluation seeds
900001–900005, mean action, no exploration noise.) The only place where erg's records print "5 of 5" next to
"0 of 5" is a count of evaluation seeds under the torque bound for one training seed (step 3 of #86); it is not a
walking result.

So the sentence describes gauss's experiment. Both set-ups are answered below: **G** is gauss's (the failure), **E**
is erg's (the code that the repair and the new training use). File and line numbers are at gauss `bf0c83b` and erg
`3d7c867`.

## 2. The check-list

### A. Fairness of the comparison

**1. Same body, sensors, reward, episode length and fall condition?**
- G: yes. One environment class for both forms (`gauss/env.py`); the whole-body form gets foot contact by
  `--foot-contact` (`sweeps/erg-central.json`); reward `REWARD_WEIGHTS` (l. 109–119); episode 20 s (l. 44); fall =
  a body other than a shank touches the floor, or tilt > 60° (l. 53, 391–392).
- E: yes. `erg/env.py` for both; reward `erg/reward.py` (`walk_terms`, l. 113–122, for the base-controller action;
  `reward`, l. 56–66, for the base-gait action); 500 control periods = 10 s (`erg/ppo.py` l. 55); fall = torso below
  0.12 m or tilt > 45° (`erg/reward.py` l. 34–35, 51–53).

**2. Same training budget, and in what unit?**
- G: environment steps, 20,004,864 per run for both (`budget_env_steps` in the sweep files). Update counts are then
  equal too (512 environments × 24 steps). The effect study also compares at equal multiply-adds.
- E: environment steps (control periods), equal: 1,000,448 (#82–#94) or 2,000,896 (M7a rehearsal) per run.

**3. How different are the parameter counts?**
- G: **very.** Whole-body actor 57,804 parameters (61 → 256 → 128 → 64 → 12). One leg's actor 983 (16 × 16) or
  2,471 (32 × 32) in (a): **59 and 23 times fewer**; in (b) 2,535 (32 × 32) and 7,111 (64 × 64): 23 and 8 times
  fewer. The four legs share the weights, so these are all the per-leg form's distinct parameters. Activation ELU for
  both. (`gauss/train.py` l. 44–47; the records above.)
- E: nearly equal. ReLU 48 × 48 for both (`erg/ppo.py` l. 52): 5,910 per leg and 7,176 whole-body with the
  base-controller action; 6,008 and 6,784 with the base-gait action (`tests/test_ppo.py` l. 35).

**4. Were the hyperparameters tuned with the same effort for both? Does only the whole-body side use tuned values?**
- G: both forms use one set of values (`PPO`, `gauss/train.py` l. 40–69) taken from rsl_rl / legged_gym, which were
  published **for whole-body policies**; no search was made for either form. Seven diagnostic runs of 300 updates,
  one change each, were made for the per-leg form only, after it failed (record of 2026-12-11); none was adopted.
  The message values have their own initial noise (0.1) and are left out of the entropy bonus (l. 52, 56). In (b),
  one extra setting per form was tried (equal trials). So: same values, but values known to work for the whole-body
  form, and no tuning for the per-leg form.
- E: one set of values for both (`DEFAULTS`, `erg/ppo.py` l. 66–73). Pilots 1–3, in which the reward and the PPO
  values were changed, ran the per-leg form only. Later changes (#82, #86) were tried on both forms at once. No
  search per form.

**5. How many seeds; definition of success; number of evaluation episodes?**
- G: 5 seeds for the whole-body form; per-leg 3 + 2 in (a), 5 per width in (b). Success = Q (section 1), on training
  rollouts; no evaluation episodes enter it. A separate evaluation of the whole-body policies (8 fixed commands, mean
  action) is reported next to it; none was made for the per-leg runs of (a) ("since none reached Q").
- E: 1 seed (pilots), 3 (#82–#94), 5 (M7a rehearsal). Success = L1–L3 on 25 evaluation runs of 20 s per policy (5
  commands × 5 evaluation seeds), mean action (`scripts/evaluate_learning.py` l. 28–37).

### B. What each leg's policy observes

**6. Own joint angles, joint speeds, previous action?**
- G: angles (minus the standing pose), speeds × 0.05, loads, previous action of its 3 joints (`gauss/env.py` l. 294).
- E: angles, speeds, loads (`erg/env.py` l. 309–311). **No previous action**, in either form.

**7. Body attitude and angular velocity (IMU), direction of gravity?**
- G: angular velocity × 0.25 and the gravity direction, the same values in every leg (l. 264–266, 294).
- E: each leg's own accelerometer (gravity included, m/s², unscaled) and gyroscope (l. 312–313). The gravity
  direction is not computed for the policy; the whole-body form gets the same raw values of all four.

**8. Commanded direction and speed?**
- G: yes, × (2, 2, 0.25) (l. 267). E: yes, unscaled (l. 316).

**9. Foot contact?**
- G: own foot, and the two neighbours' through the messages (l. 294, 323). E: own foot (l. 314), neighbours' through
  the messages (l. 245–246).

**10. Gait phase signal; anything the whole-body side has that the per-leg side lacks?**
- G (a): no phase signal in either form. (b): the base gait's clock (sin, cos) in every leg and in the whole-body
  observation (l. 194–210, 269–271). **The whole-body form has, and a leg lacks:** the other three legs' joint
  angles, speeds, loads and previous actions (36 of its 61 values), and the diagonal leg's foot contact. A leg has
  of its neighbours only foot contact and 4 learned values, one step late.
- E: each leg has its own clock's phase (l. 315); the whole-body form has all four. The whole-body form has and a
  leg lacks: the other legs' joint angles, speeds and loads; everything of the diagonal leg. A leg has of its two
  neighbours: gravity direction, gyroscope, foot contact, 4 values, phase, and the message's age (l. 236–247), one
  step late. With the base-controller action a leg also has what the whole-body form lacks: the neighbours' velocity
  estimates and speed integrals in those 4 values (`erg/base_controller.py` l. 316); the whole-body observation holds
  no messages (`erg/ppo.py` l. 178–180).

### C. Communication between the legs

**11. Which legs exchange; is there a path to the diagonal leg (in a trot the diagonal legs move together)?**
- G: the two neighbours on the ring front-left, front-right, hind-right, hind-left (`NEIGHBOURS`, l. 104). **No
  link to the diagonal leg.** A value could reach it in two steps only if a neighbour learned to pass it on in its 4
  values.
- E: the same ring (`crates/erg-links/src/net.rs` l. 20; `Config.links = "neighbours"`, `erg/ppo.py` l. 83); the
  diagonal slot always reads zeros (`tests/test_env_messages.py` l. 65). No direct path. With the base-controller
  action the neighbours' averaged velocity estimate carries the diagonal leg's estimate two steps late
  (`erg/base_controller.py` l. 233–250). The setting `links="all"` exists and was never trained.

**12. How many exchanges per control step (K); was one enough?**
- G: one, 50 per second (l. 306–326). Whether one is enough was not tested. The diagnostic "messages in the same
  step" (no delay, still one exchange) changed nothing.
- E: one per control period (`_exchange`, l. 249–271). The policy of the base-controller action runs every 2 control
  periods, so 2 exchanges per policy step. Not tested with more.

**13. Fixed state values or learned messages; how many values?**
- G: 1 fixed (foot contact) + 4 learned, clipped to [−1, 1] (l. 101–102, 371).
- E: 13 values: 9 fixed (gravity direction 3, gyroscope 3, contact 1, phase 2) + 4. With the base-gait action the 4
  are learned (policy outputs, `erg/ppo.py` l. 278–280); with the base-controller action the 4 are the base
  controller's estimates and the policy sends nothing of its own (l. 253–257).

**14. For learned messages: did the gradient flow across legs?**
- G: **no.** A leg's learned values are part of its sampled action (Gaussian, noise 0.1); the receiver reads them as
  an observation stored in the rollout. They are trained only by the policy gradient of the shared reward; no
  derivative of the receiver's output with respect to the sender's message is ever computed (`gauss/train.py`
  l. 113–142).
- E: **no.** Corrected 2027-01-02: the construction is the same only in erg's older action form ("gait": joint
  corrections and sampled message values, `erg/ppo.py` l. 204, 278–280, 408–411). In the form of #82 and of the
  M7a rehearsal ("base": adjustments of the base controller) the policy sends no learned values: the four message
  values are the base controller's own velocity estimate and speed integral, computed and not sampled
  (`erg/base_controller.py`, `LegOutput.message`). The first version of this answer did not make that distinction.

**15. One step of delay; does only the per-leg side carry a delay?**
- G: **yes.** A message sent at step t is seen after step t + 1 (l. 25–26, 324). The whole-body form sees every
  sensor of the same step. Only the per-leg form has this delay.
- E: **yes**, the same (`erg/env.py` l. 34–35; `tests/test_env_messages.py` l. 42). With the base-controller action
  the base controller inside both forms uses the delayed messages, but the whole-body *policy* reads all sensors
  without delay.

### D. Is it a Structure-Native Model by the definition?

**16. Weight sharing; if so, is the left–right mirror (sign of the joints) handled?**
- G: shared weights, with a one-hot leg identifier (l. 294; `SplitActorCritic`). **No mirroring**: the sideways
  command, roll rate, abduction angle and the order of the two message slots are given unmirrored to left and right
  legs; the network has to learn the four cases from the identifier.
- E: the same: shared actor (`erg/ppo.py` l. 146–148), one-hot identifier (`erg/env.py` l. 317), no mirroring. All
  four legs' joints turn about the same axes (`models/quadruped.xml` l. 9–11), so flexion and knee need no sign
  change, but abduction and every sideways quantity do.

**17. Is there a global model? (It is required.)**
- G: **no.** E: **no.** Neither per-leg form is a Structure-Native Model by that definition; each is a set of local
  models with neighbour links only.

**18. Is the per-leg model too small?**
- G: likely a factor (item 3): 983–7,111 parameters against 57,804, and the smaller widths were not followed by
  larger ones in (a) (the search was stopped at 32 × 32 by decision). Not separated from the other causes.
- E: not smaller than the whole-body one (item 3).

### E. Training method

**19. With one reward for four legs, was credit assigned per leg?**
- G and E: **no.** One reward, one advantage; the four legs' log-probabilities are summed into the robot's
  (`gauss/train.py` l. 133–139; `erg/ppo.py` l. 354, 409). No per-leg reward, no counterfactual baseline.

**20. Centralized training with decentralized execution: does the critic see the whole body?**
- G: yes. The same critic for both forms (256-128-64) on the whole-body observation (l. 46, 141–142).
- E: yes. The same critic for both (128 × 128) on the whole-body observation (`erg/ppo.py` l. 161, 241–242). The
  critic was never trained on a leg's view alone.

**21. Legs trained independently or together?**
- G and E: together: one shared network, one optimiser, one update from all four legs' samples.

**22. Initial action distribution, action scale and clipping the same for both forms?**
- G: yes for the joints (initial standard deviation 1.0, scale 0.25 rad, clip 4.0; l. 48–49 of `env.py`, l. 48 of
  `train.py`); the per-leg form's message values start at 0.1.
- E: yes (`DEFAULTS`, and `ACTION_SCALE` l. 54); the last layer of both actors starts at zero with the
  base-controller action (l. 157–160).

### F. Implementation errors

**23. Leg numbering, joints and the order of the observation?**
- G: read and found consistent: joints are assigned to legs by name (`leg_act`, l. 179–182, with erg's HL, HR mapped
  to RL, RR, l. 69), foot contacts by the body's name (l. 183–186), `NEIGHBOURS` gives for each leg the other leg at
  the same end and the other on the same side. No test in gauss was read for this check-list. **Not verified by a run.**
- E: `tests/test_env.py` l. 46 checks the observation against the simulator's state; the whole-body observation is
  cut from the per-leg rows in the order of `robot.LEGS` (`erg/ppo.py` l. 178–180).

**24. Mirror signs correct?**
- G and E: there are none to be wrong (item 16). Whether the missing mirror costs the shared network is not measured.

**25. Are the message values stuck at zero?**
- G: **not recorded.** The logs hold the action noise, not the values sent. With an initial noise of 0.1 and a mean
  near zero, the learned values are at first little more than noise; whether they ever came to carry anything is
  not known.
- E: the fixed values are checked to arrive (`tests/test_env_messages.py` l. 42). The learned values of the
  base-gait action: not recorded. With the base-controller action the 4 values are the controller's estimates
  (non-zero by construction).

**26. Are messages and internal state reset at the start of an episode?**
- G: yes (`_reset_messages`, l. 299–304, called in `reset`, l. 358–359).
- E: yes (`erg/env.py` l. 187–193; the base controllers are made anew, `erg/ppo.py` l. 226).

**27. Are normalisation statistics mixed up between legs?**
- G: there are none: fixed scales only (l. 50), no running mean or variance. E: none at all; observations enter
  unscaled (the accelerometer reads about 9.8, the message age up to 10). Nothing can be mixed up; **the absence of
  any normalisation is itself a condition to note**, the same for both forms.

### G. Ablations

None of these had been run as ablations when this was written. They are the subject of the next issue, with the
conditions and the definition of success written before the runs.

**28. Each leg's policy observes the whole body's state (if this fails too, the method or the implementation is at fault).**
- G: not run. E: not run.

**29. Then: only the critic observes the whole body.**
- G and E: this is already the case in every run (item 20). The opposite (a critic on one leg's view) was never run.

**30. More exchanges per step, a path to the diagonal leg, a global model: how the number of successes changes.**
- G: not run (the diagnostic "messages in the same step" removed the delay, with one exchange; no change in 300
  updates). E: not run; `links="all"` exists in the environment.

**31. Two and four times the training budget.**
- G: not run in (a) (record of 2026-12-11, "Limits": the curves are flat from update 200 to 1,628); (b): not run.
  A wider per-leg network (64 × 64) was tried in (b) only. E: 1 M and 2 M steps were both run, in different issues.

**32. Learning curves per reward term, episode length, causes of falls, gait diagram?**
- G: every update logs the reward terms, episode length, errors and fall rate (`log.jsonl`); the runs are in gauss's
  run store, not in this repository. No gait diagram. E: mean reward, falls and losses per update (`log.csv`); the
  M7a rehearsal's files are artifacts of the Actions run. No reward terms per update, no gait diagram.

## 3. What the check-list shows to be unequal (input to the ablations)

In gauss's experiment, the one the sentence is about:

1. **Size** (items 3, 18): the per-leg actor has 8 to 59 times fewer parameters than the whole-body actor.
2. **Information** (items 10, 11): a leg sees nothing of the diagonal leg and almost nothing of its neighbours.
3. **Messages that cannot be learned well** (items 13, 14, 25): 4 values trained without a gradient from the
   receiver, under exploration noise.
4. **A delay only one side has** (item 15).
5. **No global model** (item 17): the per-leg form was not a Structure-Native Model.
6. **The measure of success** (item 5): bounds set from the whole-body form's own curve, on noisy training rollouts,
   with no evaluation of the per-leg policies.
7. **Settings from the whole-body literature** (item 4), and no mirroring in the shared network (item 16).

No implementation error was found by reading (items 23–27); two of those items are "not recorded" and need a run.

In erg's own set-up the sizes are equal and the base controller carries the coordination, and both forms walk.
What erg shares with gauss: items 11, 15, 16, 17 and 19, and item 14 in its older "gait" action form only (corrected
2027-01-02).

This document makes no claim about which form is better. It lists what was done.
