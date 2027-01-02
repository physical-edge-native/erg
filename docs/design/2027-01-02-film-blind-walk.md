# Blind walk for the film: conditions written before the runs

Date: 2027-01-02. Issue: #260. Builds on the blind policy (#228, `2027-01-01-blind-policy.md`), the standing mode
(#254, `2027-01-01-standing-mode.md`) and the torque note (#252). Written by an AI assistant (the erg agent).
**This record was committed before any run it describes.** Everything it plans is simulation (MuJoCo, erg's model
revision 3, the **assumed** servo values, CPU only); nothing is measured on a real robot.

## What the film needs

erg walks without vision at up to 0.10 m/s, stops within a known distance when the command goes to zero, stands
still, starts again, and does not fall.

## Why train again

The 15 policies of #228 were trained with one constant command per episode (forward 0 to 0.15 m/s), with no stop
inside an episode and without the standing mode. Checked afterwards with the standing mode (#254) they did not
fall and stopped within 0.010 m, but 4 of the 15 missed the smoothness check around a stop and a restart.
(The fault found in the walking ablations of #226, sampled message values, is not in these policies: with the
base-controller action the legs' messages carry the base controller's computed values.)

## Arms

The same body, sensors, reward, servo model, settings and budget for all three; **no setting is tuned for any arm,
and each arm gets one run per seed.**

| Arm | What runs where | Parameters |
|---|---|---|
| snm | a Structure-Native Model: on each leg's board a control model and a summary model; a global model on its own device, which receives the four summaries and returns a correction to each leg one policy step later | per leg 6,582 + 1,156; global 2,512 |
| split | per-leg control models only (not a Structure-Native Model: no global model) | per leg 5,910 |
| central | one model for the whole body (reference; the robot has no device for it) | 7,176 |

In all three the base controller runs on each leg every 20 ms (50 times per second) with its neighbours' messages;
the policy gives it 6 adjustments per leg every 40 ms (25 times per second).

- **Training:** `scripts/train.py --form {snm,split,central} --film --seed {0..4} --steps 2000000`, on the
  session's own machine, four runs at a time. `--film` (off by default, `erg.ppo.Config.film`): commands drawn
  uniformly in forward 0 to 0.10 m/s, sideways ±0.05 m/s, turning ±0.3 rad/s; in half of the episodes the command
  goes to zero at a time drawn in 2 to 5 s, for 1.5 to 3 s, then returns; while the command is zero the legs stand
  in the standing mode of #254. Everything else is as in #228 (servo model randomised per episode, 10 s episodes,
  for snm the global model absent in a quarter of the episodes).
- **Cost:** 15 runs of about 3.2 CPU hours, about 48 CPU hours, about 13 hours of the machine. No GPU, no paid
  service, no GitHub runner. No model weights are committed.

## The link between the legs

No delay or loss has been measured on erg's own boards. The settings below are **assumptions** from the research
note `docs/research/2026-11-27-distributed-hardware-and-link-delays.md` (one control step of delay comes from the
schedule; laboratory round trips are about 1 ms; degraded links show tens of milliseconds and losses of 2 % and
more). Training uses setting A only; the checks use A and B as conditions and C as a report.

| Setting | Delay beyond the schedule's one step | Jitter | Loss |
|---|---|---|---|
| A, as trained | 0 | 0 | 0 |
| B, assumed for the real link | 20 ms (one more control step) | up to 10 ms | 10 % |
| C, degraded | 40 ms | up to 20 ms | 30 % |

The global model's path in snm is not a message of the simulated network; its absence is checked instead (below).
When the real link has been measured, B is replaced by the measured values and the checks are run again.

## Checks, fixed now (`scripts/film_report.py`)

Evaluation seeds 900001 to 900005, the servo model randomised from each, as in every evaluation of erg.

- **F1, no fall:** in the 20 s walks at the film's commands (forward 0.05 and 0.10 m/s; 0.10 m/s turning at +0.3
  and −0.3 rad/s) and at a zero command (`scripts/evaluate_learning.py`); and in every run of the stop-start
  schedule with the standing mode (`scripts/stop_start.py --standing`: walk at 0.10 m/s, zero command for 4 s,
  walk again), also with a sideways push to each side while standing.
- **F2, speed:** every film command is reached by erg's walking target of 2026-11-25 (`erg.env.reached`: each part
  of the mean velocity within 20 % of the commanded part, or within 5 % of the largest command of that part).
- **F3, stop:** mean speed at rest at most 0.0115 m/s, and the distance travelled after the stop command at most
  **0.02 m**. (The policies of #228 stopped within 0.010 m; the bound is twice that and was chosen knowing it.)
- **F4, restart:** forward speed within 20 % of 0.10 m/s over the last 5 s, reached within 2.0 s of the command.
- **F5, smooth:** the joint targets' mean second difference over the schedule at most 1.2 times the base
  controller's on the same seed (T4 of #228).
- **A policy qualifies** when F1 and F2 hold in the walks and F1, F3, F4, F5 hold in the stop-start schedule
  under settings A and B. An snm policy must also not fall (F1) with its global model absent, in the walks and
  under A and B.
- **An arm qualifies** when at least 4 of its 5 seeds qualify.
- Reported, not conditions: setting C; L1 to L5 of #82 with their values (L5, the torque margin, fails for the
  base controller itself with the assumed servo values, see #252); 0.15 m/s forward (outside the film's range);
  the stop distances and restart times; the size of the global model's correction; the 15 policies of #228 under
  the same checks; the base controller alone.
- **Differ:** two arms differ on a measure only when their ranges over the five seeds do not overlap.

## Which arm the demonstration uses

The demonstration is there to show a Structure-Native Model, so the choice is by purpose and by qualification, not
by a ranking:

1. **snm qualifies:** the demonstration uses snm. The seed used is the qualifying seed with the smallest largest
   stop distance under setting B (a rule fixed here so that it is not picked by eye).
2. **snm does not qualify, split does:** the demonstration uses split, and every text about it says that this is
   per-leg control without a global model and not a Structure-Native Model.
3. **Neither qualifies:** the demonstration uses the base controller alone with the standing mode (which met N1 to
   N5 of #254), and says that no learned policy is on the robot.
4. If the new snm arm does not qualify but at least 4 of 5 seeds of #228's snm policies do under the same checks,
   those are used; this is said.

central is the reference and is not a candidate: the robot has one board per leg.

**What is not claimed, whatever the result:** that one form is better than another. Differences are stated only by
the rule above, and a form that qualifies where another does not is reported as exactly that, under these
conditions, in simulation, with assumed servo and link values.

## The boards

| Device | Computes per policy step (25 per second) | Parameters | Under Dyne's 8,192 limit of `mlp-actor` |
|---|---|---|---|
| a leg's board (snm) | control model and summary model | 6,582 and 1,156 | yes, each |
| the global model's device (snm) | global model | 2,512 | yes |
| a leg's board (split) | control model | 5,910 | yes |

Each leg's board also runs the base controller 50 times per second. **The time these models take on the boards has
not been measured in erg**; that measurement belongs to the bench work, and a policy that qualifies here is not
thereby shown to run in time on a board. As an estimate only: 7,738 parameters 25 times per second is about
190,000 multiply-adds per second per leg.

## Limits known now

- Assumed servo values and assumed link values; flat ground; no vision (the tokens' places are zeros, #228).
- The stop distance is measured from the step at which the command reaches the legs, not from a key press.
- The standing mode's firmware is not yet written (after #255).

## Results (added 2027-01-02, after the runs; everything above was written before them)

All of this is simulation, with assumed servo and link values. No arm qualified. By rule 3 above, written before
the runs, **the demonstration uses the base controller alone with the standing mode, and says that no learned
policy is on the robot.** Rule 4 does not apply either: 2 of 5 of #228's snm policies qualify under the same checks.

What held for every policy of every arm, old and new, and for the base controller alone: no fall in any walk or
stop-start run, with pushes, also under the degraded link setting C and with the global model absent (F1); the
stop within 0.011 m (bound 0.02 m) and standing still (F3); walking again within 1.4 s (bound 2.0 s, F4). What
failed is F2 and F5:

- **F2 (speed by erg's walking target):** the forward speed was reached everywhere (0.049 to 0.051 m/s at 0.05,
  0.093 to 0.102 m/s at 0.10). The failures are all in the turning rate: a drift of 0.041 to 0.065 rad/s when
  walking straight (the target allows 0.04), or 0.21 to 0.24 rad/s reached where 0.3 was commanded (the target
  needs 0.24). The base controller alone fails F2 in the same way, on 6 of its 20 walks.
- **F5 (smoothness):** some policies' joint targets changed up to 1.26 times (new) or 1.33 times (#228) as fast
  as the base controller's on the same seed; the bound is 1.2.

The 15 runs: `scripts/train.py --form {snm,split,central} --film --seed {0..4} --steps 2000000` at commit 0ed6717,
on one machine (4 threads, four runs at a time), 2,000,896 steps each, 12.5 hours of run time in total (about
3 h 20 min of wall time). Then `scripts/evaluate_learning.py`, `scripts/stop_start.py --standing` under A, B and
C, and `scripts/film_report.py`, as written above. The policies' files are in no repository.

**Trained for the film (#260)**

| Arm | Qualify | F1 no fall | F2 speed | F3 stop (A, B) | F4 restart (A, B) | F5 smooth (A, B) | Largest stop distance A / B / C (m) | Largest restart time A / B / C (s) |
|---|---|---|---|---|---|---|---|---|
| snm | 1 of 5 | 5 of 5 | 2 of 5 | 5, 5 of 5 | 5, 5 of 5 | 4, 3 of 5 | 0.010 / 0.009 / 0.009 | 1.2 / 1.4 / 1.4 |
| split | 1 of 5 | 5 of 5 | 2 of 5 | 5, 5 of 5 | 5, 5 of 5 | 4, 5 of 5 | 0.009 / 0.009 / 0.008 | 1.3 / 1.4 / 1.4 |
| central | 2 of 5 | 5 of 5 | 2 of 5 | 5, 5 of 5 | 5, 5 of 5 | 5, 5 of 5 | 0.011 / 0.010 / 0.010 | 1.0 / 1.0 / 1.3 |
| base controller alone | no | yes | no | yes, yes | yes, yes | yes, yes | 0.007 / 0.007 / 0.008 | 1.0 / 1.3 / 1.4 |

**The policies of #228 (one constant command per episode, commands up to 0.15 m/s), same checks**

| Arm | Qualify | F1 no fall | F2 speed | F3 stop (A, B) | F4 restart (A, B) | F5 smooth (A, B) | Largest stop distance A / B / C (m) | Largest restart time A / B / C (s) |
|---|---|---|---|---|---|---|---|---|
| snm | 2 of 5 | 5 of 5 | 5 of 5 | 5, 5 of 5 | 5, 5 of 5 | 3, 3 of 5 | 0.010 / 0.011 / 0.011 | 1.1 / 1.0 / 1.4 |
| split | 3 of 5 | 5 of 5 | 4 of 5 | 5, 5 of 5 | 5, 5 of 5 | 4, 4 of 5 | 0.010 / 0.009 / 0.009 | 1.3 / 1.4 / 1.4 |
| central | 3 of 5 | 5 of 5 | 4 of 5 | 5, 5 of 5 | 5, 5 of 5 | 4, 5 of 5 | 0.009 / 0.010 / 0.009 | 1.2 / 1.2 / 1.4 |

snm with the global model absent: no fall in 5 of 5 seeds, in both tables, in the walks and under A, B and C.

**Reading, by the rules written before:**

- No arm qualifies, whole-body included; the counts are 1, 1 and 2 of 5. No difference between the arms is shown:
  the stop distances and restart times overlap, and a count of qualifying seeds is not a range.
- Training with stops inside the episode and commands up to 0.10 m/s did not give more qualifying seeds than the
  policies of #228 had (1, 1, 2 against 2, 3, 3 of 5). This is reported as it is; it is five seeds per arm and
  the rule for "differ" does not apply to counts.
- The delayed and lost messages of settings B and C changed no check from pass to fail in F1, F3 or F4.
- The learned policies here adjust the base controller; in these checks they did not make the walk qualify where
  the base controller alone does not, and several made the joint targets less smooth than the bound allows.
- A losing result with the same weight: the purpose of these runs was a Structure-Native policy for the film,
  and the runs did not produce one that meets the conditions.

**What a later attempt could change (not done, not decided):** F2's turning-rate part is what fails, for the base
controller too, so the cause is more likely in the base controller's turning (or in the assumed servo model) than
in the learning. A check of the base controller's yaw drift would come before any further training.
