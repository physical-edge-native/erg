# Blind walk for the film, second round: conditions written before the runs

Issue #266. **This is a second experiment, after a first one that failed.** In the first round (#260,
`2027-01-02-film-blind-walk.md`) no arm qualified: snm 1 of 5 seeds, split 1 of 5, central 2 of 5, where 4 of 5
were needed; by that record's rule the film's walk is the base controller alone with the standing mode, and that
stays so whatever this round gives, unless the coordinator or the maintainer decides otherwise. What failed was
the turning-rate part of erg's walking target, which the base controller alone failed too, and for some policies
the smoothness bound. #264 (`2027-01-02-base-controller-yaw.md`) found the cause in the base controller and a
repair: an integral on the gyroscope's yaw rate, 0.5 per second. This round trains the same three arms on the
repaired base controller. Everything is simulation with assumed servo and link values. This text was written by
the erg agent (an AI assistant).

Asked for by the coordinator on 2027-01-02: a new record, conditions committed before the runs, new seeds, the
same three arms, smoothness as a cost in training equal for all arms, and no loosening of the conditions later.

## What changes against the first round, and what does not

Changed, for all three arms alike:

1. **The base controller has the yaw integral** (`--yaw-integral 0.5`), in training and in every evaluation, for
   the policies and for the base controller alone.
2. **A training cost on what the smoothness check measures:** the mean absolute second difference of the joint
   targets, per control period, times a weight of 50 (`--target-smooth 50`). The weight is fixed here by
   reasoning, not tuned, and no other value is tried: the base controller's own second difference is about
   0.0075 rad, so it costs about 0.4 per policy step, against a reward of about 2.5; being 20 % rougher than
   the base controller costs about 0.08 more. The existing costs on the policy's own outputs stay.
3. **Seeds 5 to 9** for training.

Unchanged: the arms (snm, split, central; central is the reference and not a candidate for the robot), their
sizes, the film's command range and stops in training (`--film`), 2,000,000 steps, the learning settings, the
evaluation seeds 900001 to 900005, the link settings A (no loss, no delay), B (10 % loss, 20 ms delay, jitter up
to 10 ms) and C (30 %, 40 ms, up to 20 ms; reported only), and the checks' bounds.

Command: `scripts/train.py --form {snm,split,central} --film --yaw-integral 0.5 --target-smooth 50 --seed {5..9}
--steps 2000000`, one run per arm and seed, on the session's machine, four at a time (about 3.5 hours).

## Checks (the first round's F1 to F5, unchanged in their bounds)

- **F1, no fall:** in the 20 s walks at the film's commands (0.05 and 0.10 m/s straight; 0.10 m/s with +0.3 and
  −0.3 rad/s) and at a zero command; in every stop-start run with the standing mode, also with pushes.
- **F2, speed:** every film command is reached by erg's walking target (`erg.env.reached`).
- **F3, stop:** at rest at most 0.0115 m/s; stop distance at most 0.02 m.
- **F4, restart:** forward speed within 20 % of 0.10 m/s over the last 5 s, reached within 2.0 s.
- **F5, smooth:** the joint targets' mean second difference at most 1.2 times the base controller's on the same
  seed. **The reference is the base controller the policies adjust, that is, with the yaw integral**, under the
  same link setting. (It is itself up to 1.14 times rougher than the old one, see #264; so F5 here allows up to
  about 1.37 times the old controller's value. This is said so that the two rounds' F5 are not read as equal.)
- A policy qualifies when F1 and F2 hold in the walks and F1, F3, F4, F5 hold in the stop-start runs under A and
  B; an snm policy must also not fall with its global model absent. An arm qualifies with at least 4 of 5 seeds.
- Reported, not conditions: setting C; the base controller alone with the integral; L1 to L5; the stop
  distances and restart times; each policy's second difference against the *old* base controller as well.
- **Differ:** two arms differ on a measure only when their ranges over the five seeds do not overlap.

## The film's need from the demonstration's steering loop

The coordinator asked for the conditions to be derived also from what the demonstration's steering tolerates,
measured by its own simulation (oersted #30), not from erg's figures. **Those counted numbers were not in when
this was committed.** By the coordinator's decision, if they are not in by 18:00 UTC on 2027-01-02 the runs start
on erg's own walking target alone, which is what F2 is. If they come in before the runs start, a line is added
here, before the start, saying what they add; nothing above is loosened either way, then or later.

## What each outcome means

- **snm qualifies:** a Structure-Native policy meets the film's checks on the repaired base controller, in
  simulation. Whether the film then uses it is the coordinator's and the maintainer's decision, not this
  record's; the first round's rule does not carry over by itself.
- **snm does not qualify, split does:** per-leg control without a global model meets them; it is not a
  Structure-Native Model and is not called one.
- **Neither qualifies:** two rounds did not produce a learned policy that meets the film's checks; the base
  controller alone remains, and the record says which check failed.
- Whatever the counts, **no claim that one form is better than another**; differences only by the range rule.
- Also answered, and reported with the same weight if it goes against the learned policies: do the policies'
  adjustments add anything over the repaired base controller alone in these checks? It reaches all 20 walks by
  itself (#264), so on F1 to F4 a policy can only equal it; what a policy can show here is that it does not
  make the walk worse.

## Limits known now

- As in the first round: assumed servo and link values, flat ground, no vision, the standing mode's firmware
  and the integral's firmware not on the robot yet.
- The integral needs the legs' gyroscope offsets corrected (#264, second part); the simulation has none.
- The training cost's weight is one value chosen by reasoning; a different weight might give a different result.
