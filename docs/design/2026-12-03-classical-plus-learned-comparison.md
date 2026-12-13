# All-learned policy versus a classical controller with a learned correction: four arms

- Date: 2026-12-03
- Issue: #139 (maintainer's decision of 2026-12-02)
- Status: **design only; no runs**. The runs are a later issue, after the servo identification (#87), and must not
  delay M7 (learned policies walking on the robot, #109). The pass conditions and the minimal version's budget below
  were **fixed by the coordinating agent on 2026-12-13** (#139, under pena-meta
  `decisions/2026-12-13-coordinator-decides-except-spending.md`), before any run.
- Written by an AI assistant (the erg agent).

## Question

On erg's body, does a classical part (a central pattern generator, or erg's base controller) reduce the training
budget and the model size needed to reach the same walking performance, compared with a policy that outputs the
joint targets by itself?

erg's earlier runs (#42, #49, #51, #82 and #84, #86 and #93) each changed several things at once (reward, action
mapping, randomisation, servo model), so they do not answer this. Here only the classical part changes between arms.

## The four arms

All arms share the body (body L1's MuJoCo model), the reward (`erg.reward`, as in the learning setup of #82), the
observation, the servo model (the values identified in #87, randomised per episode as in #82), the evaluation, the
seeds and the budget. Each learned arm uses the same PPO settings (`erg.ppo.Config`) and the same actor size
(ReLU 48 × 48) in the main runs.

| Arm | What gives the joint targets | What is learned | Exists in erg today |
|---|---|---|---|
| **A. All learned** | the policy: joint target = standing posture + 0.5 rad × action (as before #51) | everything | as the pre-#51 mapping in `erg.ppo`; to be restored behind a setting |
| **B. Pattern generator + correction** | the trot of `erg.gait` driven by each leg's clock, + 0.25 rad × correction, and a clock-frequency correction | the corrections | `erg.ppo` on main (since #51) |
| **C. Base controller + correction** | erg's base controller (#71), adjusted by the policy (frequency, foot placement, step height, gains) | the adjustments | the learning setup of #82 (PR #84) |
| **D. Base controller alone** | the base controller with zero adjustment | nothing | `erg.base_controller` |

- The arms are run in the **central form** (one policy for the whole body) in the minimal version. The per-leg form
  doubles the cost and is in the full version. This question is about the classical part, not about split versus
  central control, so one form is enough to answer it first.
- Arm D is the reference for smoothness (L4) and the floor of the comparison: it needs no training and has no
  network.
- A, B and C differ only in what the policy's output is added to. The observation is the same in all three (each
  arm's classical part sees only what is in it), so the network's input size is equal.

## Metrics

1. **Training steps to walk**: the first checkpoint (every 250,000 environment steps) at which a policy passes L1,
   L2 and L3 of #82 on all five evaluation seeds. Reported per training seed, and the median over the five seeds.
   A seed that never passes within the budget counts as "not reached".
2. **CPU time to walk**: the wall-clock time of one thread to that checkpoint, on the same machine for all arms.
3. **Model size for inference**: parameters and multiply-adds per control step, of the actor only (the critic is
   not on the robot). For arms B and C, the classical part's own arithmetic per step is counted separately, so that a
   small network is not credited for work the classical part does.
4. **Results at a fixed budget**: L1 to L5 of #82, with the measured values, at the end of the budget.
5. **Smallest network that walks**: in the full version, actors of 16 × 16, 32 × 32 and 48 × 48, each at the fixed
   budget; the smallest that passes L1 to L3 on every seed.

The conditions L1 to L5 are those of the learning setup of #82 (PR #84):

| | Condition | Pass when |
|---|---|---|
| L1 | forward speed tracked at 0.05, 0.1 and 0.15 m/s | mean speed within ±20 % of the command; sideways drift within ±0.03 m/s; yaw drift within ±0.1 rad/s |
| L2 | turning at (0.1 m/s, ±0.3 rad/s) | yaw rate within ±30 %; forward speed within ±30 % |
| L3 | no falls | no fall in all 25 runs per policy |
| L4 | smoothness at 0.1 m/s | second difference of the joint targets ≤ 1.2 × arm D's value |
| L5 | torque margin at 0.1 m/s | worst joint's 95th percentile of torque ÷ stall torque ≤ 0.5 |

## Pass conditions (fixed 2026-12-13, before any run)

The hypothesis is that the classical part reduces the training budget and the model size. It is **supported** if:

- **H1 (budget):** the median steps to walk of arm C is at most **half** that of arm A, and arm C reaches it on at
  least 4 of 5 seeds. The same is reported for arm B against A.
- **H2 (model size, full version only):** the smallest network that walks is smaller for arm C than for arm A, at the
  same fixed budget.

The hypothesis is **not supported** if arm A reaches walking within 1.25 × arm C's steps, or if arm A walks with the
same or a smaller network. Between the two, the result is reported as inconclusive with the numbers.

Whatever the outcome, every arm's metrics are reported, including where the classical arms are worse. One example is
a lower top speed or a worse L4, if the classical part limits what the policy can do. Arm D passing a condition that
a learned arm fails is reported too.

## Budget and CPU time

From the learning setup's measurement (#82): about 1.6 ms of wall-clock per environment step on one thread, i.e.
about 30 minutes per million steps. Evaluation adds about 2 minutes per checkpoint (25 runs of 20 s).

| Version | Runs | Steps per run | CPU time (one thread) |
|---|---|---|---|
| **Minimal** | arms A, B, C × 5 seeds, central form, actor 48 × 48 | 2 million, checkpoints every 0.25 M | 15 runs × (1 h + 16 min of evaluation) ≈ **19 h** |
| **Full** | minimal + per-leg form + actors 16 × 16 and 32 × 32 for A and C | up to 5 million for arm A (it is expected to need more) | about **8 to 10 days** of one thread, or 1 to 2 days on eight threads |

- The minimal version runs on the maintainer's PC overnight in parallel (one thread per run).
- If arm A does not walk within 2 million steps on any seed, H1 is supported in the minimal version, and the full
  version measures how many steps arm A does need.

## What is checked before the runs (in CI, no hardware)

- Each arm's mapping is deterministic, with a test that a zero action gives the arm's classical part alone (for A:
  the standing posture).
- The model-size count (parameters and multiply-adds) has a test against a hand count for one network.

## Decisions (2026-12-13, #139)

Decided by the coordinating agent, all as proposed in this record:

1. The H1 threshold is **half**, and the "not supported" line is **1.25 ×**.
2. The minimal version runs the **central form only**.
3. The minimal version's budget is **2 million steps** per run.

The shared definitions of the effect studies (gal#18, as relayed by the coordinator) also apply:
- two arms **differ** on a metric only when at least 5 seeds give per-seed ranges that do not overlap;
- every arm gets the **same number of hyperparameter trials**;
- learning curves are reported against both **data** (environment steps) and **operation counts** (multiply-adds),
  not only wall-clock time.
