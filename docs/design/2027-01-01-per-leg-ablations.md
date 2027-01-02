# Ablations of the per-leg policy's failure: conditions written before the runs

Date: 2027-01-01. Issue: #226. Follows the check-list of #224 (`docs/research/2027-01-01-walking-checklist.md`).
Written by an AI assistant (the erg agent). **This record was committed before any run it describes**, except one
timing run of the whole-body reference (arm C0, seed 0), started on the session's own machine while this was being
written; that run is one of the runs below and decides nothing here.

## Question

On erg's robot, with a gait learned from scratch, gauss's whole-body policy reached its quality bound on 5 of 5
seeds and its per-leg policy on 0 of 5. Which of the inequalities found by the check-list causes this, and does a
per-leg form repaired of them, with a global model as a Structure-Native Model requires, learn to walk? If none of
the repairs helps and no fault is found, that is recorded as a limit of distributed control under these conditions.

No arm is claimed to be better than another in general. What is reported is what was measured, under these
conditions, with the failures given the same weight.

## The experiment that is repeated

`erg.walk` holds gauss's task and trainer (gauss `bf0c83b`), copied and reduced to erg's robot, with nothing changed
in the default settings (`tests/test_walk_ablations.py` checks the observation and network sizes against gauss's:
61 values and 57,804 parameters whole-body; 36 values and 2,471 parameters per leg at 32 × 32).

- **Robot:** erg's MuJoCo model at this commit (model revision 3, 1.328 kg), with its own position servos. gauss ran
  on erg `7c2f070` (1.199 kg); both reference arms are therefore run again here.
- **Task:** follow a velocity command (forward ±0.23 m/s, sideways ±0.12 m/s, turning ±0.8 rad/s, redrawn every 5 s) on
  flat ground for 20 s; joint target = standing pose + 0.25 rad × action, every joint target learned, no base gait and
  no gait clock. A fall is a body other than a shank on the floor, or a tilt above 60°.
- **Sensors, the same for every arm:** joint angles, speeds and loads, the torso's angular velocity and gravity
  direction, foot contact, the command, the previous action. What differs between arms is only which of these a
  leg's network receives, and how.
- **Reward:** legged_gym's terms as gauss set them (`erg.walk.env.REWARD_WEIGHTS`), the same for every arm.
- **Training:** PPO with gauss's settings (`erg.walk.train.PPO`: 512 environments × 24 steps, learning rate 1e-3
  adapted from the KL, entropy bonus 0.01, initial action noise 1.0), the same for every arm. **No setting is tuned
  for any arm: every arm gets zero trials beyond the one run per seed.** The critic is the same network
  (256-128-64) on the whole-body observation in every arm but L32.
- **Budget:** 20,004,864 environment steps per run (1,628 updates), CPU only.
- **Seeds:** 0, 1, 2, 3, 4 for every arm.

## Arms

Each arm changes one thing from a reference, so that a change in the result can be read as that thing's effect.

| Arm | What it is | Changed from | Check-list item |
|---|---|---|---|
| C0 | whole-body policy, 256-128-64 | — (reference: gauss's 5 of 5) | |
| P0 | per-leg policy as gauss ran it: 32 × 32, two neighbours' messages (foot contact and 4 sampled values, one step late) | — (reference: gauss's 0 of 5) | |
| P64, P256 | P0 with a per-leg network of 64 × 64, and of 256-128-64 (the whole-body actor's widths) | P0 | 18 (size) |
| W32 | every leg's network also receives the whole-body observation | P0 | 28 |
| W256 | the same at 256-128-64 | P256 | 28 |
| L32 | the critic sees one leg's observation only (averaged over the legs) | P0 | 29, reversed |
| D32 | a third message slot: the diagonal leg | P0 | 30 (diagonal path) |
| N1 | the messages are computed inside the network from the sender's own values of the step before (5 values, one step late, as in P0), so that the gradient crosses the legs; nothing but the joint targets is sampled | P0 | 14 |
| N2, N4 | 2 and 4 exchanges per control step: the first as in N1, the later ones within the step | N1 | 30 (exchanges) |
| ND | N1 with the diagonal link | N1 | 30 (diagonal path) |
| NG | N1 with a global model: each leg sends a 4-value summary; the global model (1,072 parameters, its own device) returns a 4-value correction to each leg, one step late | N1 | 30, 17 (global model) |
| R | the repaired form proposed here: per-leg networks of 64, 2 exchanges, a global model | — | all of the above |
| P0 × 2, P0 × 4 | P0 trained on to 40 M and 80 M steps | P0 | 31 |

Item 29 as the check-list words it (only the critic sees the whole body) is already P0: the critic saw the whole
body in gauss's runs. L32 is its reverse, to see whether that mattered.

**Delay.** Every message between legs that is not an extra exchange within the step is one control step late, in the
sampled and in the computed form alike; the global model's path is one step late in both directions taken together.
The whole-body policy has no delay, as in gauss's runs. The extra exchanges of N2, N4 and R happen within the 20 ms
control step; they are what "more exchanges per step" tests.

**What a leg's device computes** in N1 to R is one network of at most 7,564 parameters (under the 8,192 limit of
Dyne's `mlp-actor`); what crosses between devices are 5 values per link and exchange, and with the global model 4
values up and 4 down per leg and step. A Structure-Native Model needs the global model; P0 to ND have none and are
not Structure-Native Models. NG and R are.

## Measures and the definition of success, fixed now

1. **Q on the training metrics (the measure of the original result).** A run reaches Q when, for 20 updates in a
   row within its budget, the mean linear-velocity error is ≤ 0.035 m/s, the mean yaw-rate error ≤ 0.22 rad/s and
   the share of ended episodes that ended in a fall ≤ 0.05 (`erg.walk.arms.q_reached`). These are gauss's bounds of
   2026-12-04, unchanged. They were set from the whole-body policy on a lighter model, which favours that arm; they
   are kept because the question is about that result.
2. **The same bounds without exploration noise.** The final policy's mean action on eight fixed commands, 10 s each
   (`erg.walk.evaluate`): mean linear error ≤ 0.035 m/s, mean yaw-rate error ≤ 0.22 rad/s, no fall.
3. **An arm succeeds** when at least 4 of its 5 seeds reach Q (measure 1). The count under measure 2 is reported
   next to it; where the two disagree, both are stated and neither is preferred after the fact.
4. **Two arms differ** on a measure only when their ranges over the five seeds do not overlap (the shared rule of
   the effect studies). The measures compared: the three errors of measure 1 averaged over the last 20 updates, and
   the steps to Q where both arms reach it on every seed.
6. **A measure derived from neither form (added 2027-01-01 at the coordinator's request, after this record's first
   commit).** When it was added, 8 of the 70 runs had finished (arms NG and R only; neither reference arm had
   started), and it needs no new run: it is computed from the evaluation every run already stores. It is erg's own
   walking target, written on 2026-11-25 before any training of either form
   (`docs/design/2026-11-25-walking-targets.md`, `erg.env.reached`, reading of #163): a command is reached when the
   robot does not fall and each part of its mean velocity is within 20 % of the commanded part, or within 5 % of the
   largest command of that part where that is wider. **A run walks** when it reaches all eight evaluation commands
   (mean action, 10 s each, the mean taken after the first second). **An arm walks** when at least 4 of its 5 seeds
   do. Because measure 1's bounds come from the whole-body form, **this measure decides where the two disagree**;
   measure 1 is still reported, as the measure of the original result. This replaces the last sentence of item 3.
5. Reported for every run, not conditions: the learning curves per reward term, the episode length, the falls by
   cause (tilt, or a body on the floor), the gait diagram of the final policy at 0.115 m/s forward, the size of the
   sampled message values (check-list item 25), parameters per device, CPU time.

## How the outcomes will be read

- **C0 on fewer than 4 of 5 seeds:** the whole-body result is not reproduced on the heavier model; said first, and
  the other arms are then read against C0 as measured.
- **P0 on 4 or more:** the failure is not reproduced in erg; said first.
- **Item 28.** W256 fails: the training method or the implementation is at fault (with the whole state and the
  whole-body actor's widths, a leg's network has everything the whole-body actor has); the ablations stop there
  until the fault is found. W256 succeeds and P256 fails: what a leg can see is the cause at that size. W32 against
  P0 says the same at 32 × 32; W32 fails and W256 succeeds: size matters even with the whole state.
- **Item 18.** P64 or P256 succeeds: the per-leg network of gauss's runs was too small.
- **Item 29.** L32 cannot do better than P0 by the expectation; if it does, that is reported as it is.
- **Items 14 and 30.** N1 against P0: the gradient across legs. N2, N4, ND, NG against N1: exchanges, the diagonal
  path, the global model. D32 against P0: the diagonal path with sampled messages.
- **Item 31.** P0 at 40 M and 80 M steps reaching Q: the budget was the limit.
- **The repaired form R** succeeds or fails as measured; it is the form proposed before the runs, and no other form
  is put in its place afterwards without saying so.
- **A limit of distributed control:** if W256 succeeds (no fault in the method), and no arm in which a leg sees only
  its own values and its messages (P0, P64, P256, D32, N1, N2, N4, ND, NG, R, P0 × 4) succeeds, the record says:
  under these conditions a gait is not learned from scratch by per-leg control with the communication tried, within
  four times the budget in which the whole-body policy learns it.

## After W256 failed: the search for the fault (written 2027-01-01, before the diagnostic runs)

**What had been measured when this was written** (run 53133308372 at `e74cc47`, 16 of 70 runs finished; the tables
come in the results record): W256 reached Q on 0 of 5 seeds (linear error 0.048 to 0.135 m/s over the last 20
updates; three seeds stand still with one foot raised). NG and R reached Q on 5 of 5 seeds each, and walk on 0 of 5
each by measure 6. P0 had one seed (not reached). C0, W32 and the other arms had not finished.

**By the rule above, the fault is in the training method or the implementation, and no arm is read as a cause until
it is found.** The runs already requested go on (they are needed to find it, and the two reference arms are among
them); what stops is the reading.

**What is suspected, and why.** Of the arms finished, the ones in which a leg's message values are sampled actions
(P0, W256, as gauss ran them) do not reach Q, and the ones in which nothing but the joint targets is sampled (NG, R)
do. W256 sees the whole body's state and still carries 16 sampled message values, which (a) enter the probability
ratio and the KL estimate of the update as 16 more action dimensions with a noise of 0.1 and no entropy bonus, and
(b) come back as noise in the other legs' observations. This is check-list item 14 and 25. It is a suspicion from
3 arms, not a finding.

**Diagnostics** (`erg.walk.arms.DIAGNOSTICS`; not arms of the study, no condition above is changed):

| Run | What it is | Changed from |
|---|---|---|
| XW | W256 in which a leg sends its foot contact only: the learned message values are not computed, not sampled and read as zeros (`--comm contact`) | W256 |
| XP | P0 with the same change | P0 |

First XW on seed 0 on the session's machine, to 20 M steps, as a search (one seed decides nothing); then, whatever
it shows, XW and XP on seeds 0 to 4 on the runners, after the arms already requested.

**How they will be read** (measure 1, measure 6, and the "differ" rule, as above):

- XW succeeds (4 of 5 seeds): the sampled message values are the fault in W256. The rule of item 28 is then met in
  its repaired form (a leg that sees everything learns once that fault is removed), and the other arms are read.
  XP against P0 then says how much of P0's failure is the same fault, and XP against XW what a leg's own view costs
  without it.
- XW fails: the fault is elsewhere. Next in line, each to be written here before it runs: one network per leg
  instead of one shared by the four (with the whole state appended, a shared network must find its own leg in it);
  W256 in the computed-message form. The reading stays stopped.
- C0 fails as well (not yet measured): then W256's failure is not a fault of the per-leg form but of the task on
  the heavier model, and this section is read again from the start.

## Added after the study: arm C0L, for gal's comparison (written 2027-01-02, before its runs)

gal's first comparison of these checkpoints (gal#68) ran the whole-body policy over links it had not been trained
with. gal asked for the whole-body policy trained over the same links; the conditions, the evaluation and what each
outcome means are gal's, written before the runs in gal's record
`docs/design/2027-01-02-c0l-and-global-model-test.md` (gal#72). What erg adds is the arm:

- **C0L** = C0 with one change, the timing (`--central-links`, `erg.walk.env`): the policy reads the leg boards'
  values (joint angles, speeds, loads, foot contact) one control step old; its joint targets reach the boards one
  control step after it computes them; the torso's inertial unit, the command and its own previous output are on
  its own device and have no delay. No loss, no extra delay. The critic sees the same observation as the actor, as
  in C0. Seeds 0 to 4, 20,004,864 steps, no tuning, one run per seed.
- **Agreement with gal's runner**, checked before training: for the same policy and seed, the observations the
  policy is given and the velocity errors are equal to those of gal's `run_central` with `LinkModel()`
  (`tests/test_walk_central_links.py`; against gal `52db183` on 2027-01-02, seeds 0 to 2; that test needs a
  checkout of gal and is skipped without one; the same timing written out on the undelayed environment is always
  tested).
- C0L is not one of the study's arms: nothing in the study's reading above depends on it, and its result is read
  in gal's record by gal's rules. The rewards are computed from the targets the boards apply, as in gal's runner.

**Results:** `docs/design/2027-01-02-per-leg-ablations-results.md`.

## Cost

One run of 20 M steps takes about 45 minutes on four CPU threads. 14 arms × 5 seeds, and 60 M more steps for each
of P0's five seeds: about 85 run-units, about 65 hours of a four-thread machine. Run on GitHub's Linux runners
(free for a public repository, as for M7a, with the conditions of #199: started on purpose, Linux only, a timeout per
job, read-only permissions, no secrets, every run recorded with its commit and run id, no quiet re-runs) and on the
session's own machine. No GPU, no paid service. No model weights are committed; they stay as artifacts of the runs.

## Not in this study

- gauss's second result (the same comparison with a base gait, where the per-leg policy walks but does not hold Q):
  after this one, if time allows, with its conditions written first.
- Mirroring the left and right legs in the shared network (check-list items 16, 24): noted, not varied here.
- The real robot's servo model and erg's base controller: the policies of this study are not the ones of M7a. The
  blind policy for the demonstration is a separate issue; it takes from this study which per-leg form to use.
