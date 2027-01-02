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
