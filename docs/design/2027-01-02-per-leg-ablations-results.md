# Ablations of the per-leg policy's failure: results

Date: 2027-01-02. Issue: #226. Conditions, measures and the rules of reading:
`docs/design/2027-01-01-per-leg-ablations.md`, committed before the runs (`d907cb9`; measure 6 added at `c8f5fb4`
after 8 runs; the diagnostics at `f9864fa` before they ran). Written by an AI assistant (the erg agent).

**In this budget (20 M steps) no form, the whole-body one included, reached erg's own walking target from
scratch.** What the arms do reach, and where they differ, is a bound on training metrics that is weaker than that
target.

**Everything here is simulated** (MuJoCo, erg's model revision 3, assumed servo values, CPU only). Nothing was
measured on a real robot. No arm is claimed to be better than another in general; what follows is what was
measured under the conditions of the record, with the failures given the same weight.

## Short answer

1. **The original contrast is a contrast on one measure.** On Q (bounds on the noisy training metrics, set from the
   whole-body form), repeated in erg on the current model: whole-body (C0) 3 of 5 seeds, per-leg as gauss ran it
   (P0) 0 of 5, at 20 M steps. By the rule written before the runs (4 of 5), **the whole-body "5 of 5" is not
   reproduced** on the heavier model; the per-leg "0 of 5" is.
2. **The cause that was found is a fault of the training method, not a limit of what a leg can see:** the message
   values that gauss's per-leg form samples as extra actions. Every arm that has them fails Q at 20 M steps,
   whatever else it is given (a larger network: P64, P256; the whole body's state: W32, W256; a diagonal link: D32;
   another critic: L32). Removing them from the arm that sees everything turns 0 of 5 into 5 of 5 (XW against
   W256; the ranges over the seeds do not overlap).
3. **Per-leg forms without that fault reach Q**, seeing only a leg's own values and its messages: messages
   computed inside the network with 1 exchange (N1) 2 of 5; 2 exchanges (N2) 4 of 5; 4 exchanges (N4) 5 of 5; a
   diagonal link (ND) 4 of 5; a global model (NG) 5 of 5; the repaired form proposed before the runs (R, a
   Structure-Native Model) 5 of 5. No difference from the whole-body arm is shown for XW, N4, NG or R on the three
   training measures.
4. **It is therefore not a limit of distributed control** as the record defines one.
5. **By the measure derived from neither form (erg's own walking target, all eight commands), no arm walks at
   20 M steps, the whole-body arm included** (C0 1 of 5, XW 1 of 5, every other arm 0 of 5). The record says this
   measure decides where the two disagree. So: the repaired per-leg forms reach what the whole-body form reaches,
   and neither reaches erg's walking target from scratch within this budget.
6. **More budget helps the faulty form on some seeds only:** P0 reaches Q at 31.5, 43.8 and 56.8 M steps on three
   seeds; two seeds still stand at 80 M (1 of 5 at 40 M, 3 of 5 at 80 M; the fifth seed's run ended after this
   record was first written and was added on 2027-01-02).

## The reading, rule by rule

The rules are quoted from the record in short; "differ" means the ranges over the five seeds do not overlap.

- **C0 on fewer than 4 of 5 seeds: "the whole-body result is not reproduced on the heavier model; said first".**
  C0 reaches Q on seeds 1, 3, 4 (6.9 to 10.0 M steps). Seeds 0 and 2 end inside the bounds on average (0.027 and
  0.034 m/s; 0.16 and 0.19 rad/s) but never hold all three for 20 updates in a row. Without noise all five meet
  the bounds. gauss's runs were on a 1.199 kg model; this one is 1.328 kg.
- **P0 on 4 or more: not the case** (0 of 5): the failure is reproduced.
- **Item 28. "W256 fails: the training method or the implementation is at fault; the ablations stop there until
  the fault is found."** W256 0 of 5, W32 0 of 5. The reading was stopped (2027-01-01, after 16 runs), the
  suspicion and two diagnostics were written down, then run. XW (W256 with a leg sending its foot contact only)
  5 of 5, at 5.0 to 6.3 M steps; against W256 its linear and yaw errors are lower. XP (P0 with the same removal)
  1 of 5; no difference from P0 is shown by the rule (P0's range is wide: two of its seeds stand still), though
  XP's worst seed (0.046 m/s) is near P0's best (0.043).
  **What is not separated:** whether the sampled values hurt as 16 extra sampled dimensions in the update's
  probability ratio and KL estimate, or as noise in the receivers' observations, or both. XW removes both at once.
  XP against XW (errors higher in XP) mixes two changes, the leg's view and the network's size, and cannot say
  which matters.
- **Item 18 (size).** P64 0 of 5, P256 0 of 5, no difference from P0 shown; their linear errors (0.117 to 0.145
  m/s) are at the level of standing still. Size was not the cause while the fault was present.
- **Item 29.** L32 0 of 5, no difference from P0 shown.
- **Items 14 and 30.** N1 against P0: 2 of 5 against 0 of 5, no difference shown by the rule. Against N1: N4
  lower linear and yaw error; NG lower fall rate; N2 and ND no difference shown by the rule (4 of 5 each against
  2 of 5). D32 against P0: no difference shown (0 of 5).
- **Item 31 (budget).** Above, point 6. "P0 at 40 M and 80 M reaching Q: the budget was the limit" holds for
  three seeds and not for two; the arm's count at 80 M is 3 of 5, under the rule's 4 of 5 (fifth seed added
  2027-01-02).
- **R** succeeds on Q (5 of 5, 4.8 to 6.2 M steps) and does not walk by measure 6 (0 of 5; 4 to 7 of 8 commands).
- **A limit of distributed control:** the rule needs W256 to succeed and every own-view arm to fail. Neither
  holds: the fault was in the method, and N2, N4, ND, NG and R succeed on Q.

## What this does not show

- Nothing about a real robot, and nothing about erg's own set-up (base controller plus adjustments), where both
  forms walk (M7a rehearsal). In that set-up the policy sends no learned message values (the messages carry the
  base controller's computed velocity estimate), so the fault found here is not in it. erg's older action form
  ("gait", joint corrections with sampled message values) does have the same construction; it is not the form of
  M7a or of the blind policy. (Corrected 2027-01-02: the first version of this record said erg's own per-leg form
  had the same construction, without that distinction.)
- No tuning was done for any arm; a tuned whole-body or per-leg form may behave differently.
- The walking target is missed mostly on single commands (most runs of the better arms reach 6 or 7 of 8); which
  commands, is in the runs' stored evaluations, not analysed here.
- The end-of-training "episode length" of the result lines is not used: it averages over updates in which no
  episode ended as if the length were zero. Falls are reported as the fall rate and as counts in the evaluation.

## Runs

- GitHub Actions run 53133308372 (commit `e74cc47`): NG, R, W256, W32, C0, and P0 seeds 0 and 1. Cancelled after
  27 of 70 jobs so that the diagnostics could run first; six running jobs were lost and requested again.
- GitHub Actions run 53191654198 (commit `76d2fba`; the default settings are unchanged from `e74cc47`, the
  commit adds the contact-only option): XW, XP, N1, P64, P256, N2, ND, D32, N4, L32.
- The session's own machine (erg.walk as at `c8f5fb4`): P0 seeds 0 to 4, to 20, 40 and 80 M steps. The table uses
  these for P0. Seed 0's 20 M result is identical to the runner's to the four digits stored; seed 1's is not
  (linear error 0.1469 here, 0.1425 on the runner): runs are repeatable on one machine, not bit-identical across
  machines.
- GitHub Actions run 53292101357 (commit `788427c` = `16310d7` and the run request): C0L, seeds 0 to 4, added
  on 2027-01-02 after the study (see "Arm C0L" below).
- Two earlier run requests were cancelled before any job started. No run was repeated quietly.
- No model weights are in the repository.

Learning curves (linear-velocity error against steps, one line per seed, dashed line = Q's bound):
`images/2027-01-02-per-leg-ablations-curves.svg`.

## Arm C0L (added 2027-01-02, after the study; its conditions are in the ablation record, written before its runs)

C0L is the whole-body arm trained with its links' timing: the boards' values one control step old, its targets
one step late. Simulation, 20 M steps, seeds 0 to 4: it reached Q on 0 of 5 seeds (C0: 3 of 5); it meets the
bounds without noise on 5 of 5 (C0: 5 of 5); it walks by erg's walking target on 0 of 5 (C0: 1 of 5). By the
range rule its linear error at the end of training is higher than C0's (0.0340 to 0.0453 against 0.0205 to
0.0339 m/s; the ranges miss each other by 0.0001) and its yaw error is higher (0.203 to 0.279 against 0.113 to
0.188 rad/s); no difference in the fall rate is shown. So one control step of delay each way, with nothing else
changed, cost the whole-body form its three seeds that reached the training bound in this budget. What this
means for the comparison over links is gal's question and is read in gal's record (gal#72), not here.

## Tables (written by `scripts/walk_ablation_report.py` from the runs' result lines)

Arms are defined in the record; XW and XP are the diagnostics. "Reaches Q" and "Walks" are the arm's verdicts (4 of
5 seeds).

| Arm | Steps | Parameters per leg (global) | Seeds | Reached Q (training) | Meets the bounds without noise | Walks (erg's walking target) | Linear error (m/s) | Yaw error (rad/s) | Fall rate | Reaches Q | Walks |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C0 | 20 M | whole body 57,804 | 5 | 3 of 5 | 5 of 5 | 1 of 5 | 0.021–0.034 | 0.113–0.188 | 0.000–0.041 | no | no |
| P0 | 20 M | 2,471 | 5 | 0 of 5 | 2 of 5 | 0 of 5 | 0.043–0.151 | 0.268–0.503 | 0.020–0.263 | no | no |
| P0 | 40 M | 2,471 | 5 | 1 of 5 | 2 of 5 | 0 of 5 | 0.031–0.150 | 0.167–0.466 | 0.007–0.252 | no | no |
| P0 | 80 M | 2,471 | 5 | 3 of 5 | 1 of 5 | 0 of 5 | 0.027–0.155 | 0.141–0.486 | 0.002–0.327 | no | no |
| P64 | 20 M | 6,983 | 5 | 0 of 5 | 0 of 5 | 0 of 5 | 0.139–0.145 | 0.467–0.553 | 0.067–0.209 | no | no |
| P256 | 20 M | 51,079 | 5 | 0 of 5 | 0 of 5 | 0 of 5 | 0.117–0.140 | 0.456–0.582 | 0.042–0.278 | no | no |
| W32 | 20 M | 4,423 | 5 | 0 of 5 | 0 of 5 | 0 of 5 | 0.092–0.142 | 0.519–0.551 | 0.039–0.235 | no | no |
| W256 | 20 M | 66,695 | 5 | 0 of 5 | 1 of 5 | 0 of 5 | 0.048–0.135 | 0.406–0.549 | 0.037–0.160 | no | no |
| L32 | 20 M | 2,471 | 5 | 0 of 5 | 4 of 5 | 0 of 5 | 0.041–0.126 | 0.262–0.593 | 0.005–0.071 | no | no |
| D32 | 20 M | 2,631 | 5 | 0 of 5 | 2 of 5 | 0 of 5 | 0.038–0.148 | 0.212–0.500 | 0.008–0.209 | no | no |
| N1 | 20 M | 2,504 | 5 | 2 of 5 | 3 of 5 | 0 of 5 | 0.029–0.097 | 0.153–0.484 | 0.015–0.233 | no | no |
| N2 | 20 M | 2,504 | 5 | 4 of 5 | 2 of 5 | 0 of 5 | 0.022–0.031 | 0.113–0.174 | 0.000–0.078 | yes | no |
| N4 | 20 M | 2,504 | 5 | 5 of 5 | 5 of 5 | 0 of 5 | 0.019–0.022 | 0.100–0.123 | 0.000–0.025 | yes | no |
| ND | 20 M | 2,664 | 5 | 4 of 5 | 5 of 5 | 0 of 5 | 0.023–0.032 | 0.115–0.164 | 0.000–0.025 | yes | no |
| NG | 20 M | 2,764 (1,072) | 5 | 5 of 5 | 5 of 5 | 0 of 5 | 0.024–0.032 | 0.123–0.202 | 0.000–0.013 | yes | no |
| R | 20 M | 7,564 (1,072) | 5 | 5 of 5 | 5 of 5 | 0 of 5 | 0.021–0.026 | 0.104–0.152 | 0.000–0.010 | yes | no |
| XW | 20 M | 66,435 | 5 | 5 of 5 | 5 of 5 | 1 of 5 | 0.017–0.022 | 0.090–0.120 | 0.000–0.087 | yes | no |
| XP | 20 M | 2,339 | 5 | 1 of 5 | 1 of 5 | 0 of 5 | 0.029–0.046 | 0.137–0.270 | 0.007–0.051 | no | no |
| C0L | 20 M | whole body 57,804 | 5 | 0 of 5 | 5 of 5 | 0 of 5 | 0.034–0.045 | 0.203–0.279 | 0.020–0.049 | no | no |

Against the reference arm (ranges over the seeds of the last 20 updates; 5 seeds each needed):

- P0 against C0: lin_vel_err higher; yaw_rate_err higher; fall_rate no difference shown
- P64 against P0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- P256 against P0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- W32 against P0: lin_vel_err no difference shown; yaw_rate_err higher; fall_rate no difference shown
- W256 against P256: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- L32 against P0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- D32 against P0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- N1 against P0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- N2 against N1: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- N4 against N1: lin_vel_err lower; yaw_rate_err lower; fall_rate no difference shown
- ND against N1: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- NG against N1: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate lower
- R against C0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- XW against W256: lin_vel_err lower; yaw_rate_err lower; fall_rate no difference shown
- XP against P0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- XP against XW: lin_vel_err higher; yaw_rate_err higher; fall_rate no difference shown
- XW against C0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- N4 against C0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- NG against C0: lin_vel_err no difference shown; yaw_rate_err no difference shown; fall_rate no difference shown
- C0L against C0: lin_vel_err higher; yaw_rate_err higher; fall_rate no difference shown

Reward per step by term at the end of training (mean over the seeds; x 1000):

| Arm | Steps | action_rate | ang_vel_xy | dof_acc | feet_air_time | lin_vel_z | termination | torques | tracking_ang_vel | tracking_lin_vel |
|---|---|---|---|---|---|---|---|---|---|---|
| C0 | 20 M | -0.27 | -0.30 | -0.10 | -0.40 | -0.13 | 0.00 | -0.00 | 9.50 | 18.81 |
| P0 | 20 M | -0.67 | -0.62 | -0.16 | -0.89 | -0.14 | 0.00 | -0.00 | 7.52 | 12.24 |
| P0 | 40 M | -0.55 | -0.33 | -0.08 | -0.66 | -0.08 | 0.00 | -0.00 | 8.35 | 13.05 |
| P0 | 80 M | -0.77 | -0.33 | -0.06 | -0.61 | -0.10 | 0.00 | -0.00 | 8.48 | 13.43 |
| P64 | 20 M | -1.08 | -0.75 | -0.26 | -1.20 | -0.20 | 0.00 | -0.00 | 6.61 | 6.60 |
| P256 | 20 M | -1.48 | -0.83 | -0.34 | -1.51 | -0.21 | 0.00 | -0.01 | 6.35 | 7.60 |
| W32 | 20 M | -1.30 | -0.97 | -0.33 | -1.58 | -0.37 | 0.00 | -0.00 | 6.42 | 8.90 |
| W256 | 20 M | -0.93 | -0.80 | -0.23 | -1.24 | -0.24 | 0.00 | -0.00 | 6.83 | 10.98 |
| L32 | 20 M | -0.59 | -0.61 | -0.16 | -1.09 | -0.11 | 0.00 | -0.00 | 7.86 | 14.75 |
| D32 | 20 M | -0.89 | -0.62 | -0.18 | -1.14 | -0.16 | 0.00 | -0.00 | 7.33 | 11.76 |
| N1 | 20 M | -0.64 | -0.46 | -0.11 | -0.63 | -0.09 | 0.00 | -0.00 | 8.84 | 16.69 |
| N2 | 20 M | -0.20 | -0.23 | -0.08 | -0.43 | -0.08 | 0.00 | -0.00 | 9.45 | 18.54 |
| N4 | 20 M | -0.12 | -0.10 | -0.05 | -0.35 | -0.04 | 0.00 | -0.00 | 9.73 | 19.30 |
| ND | 20 M | -0.16 | -0.16 | -0.06 | -0.36 | -0.05 | 0.00 | -0.00 | 9.60 | 18.81 |
| NG | 20 M | -0.17 | -0.17 | -0.07 | -0.41 | -0.05 | 0.00 | -0.00 | 9.53 | 18.84 |
| R | 20 M | -0.14 | -0.15 | -0.06 | -0.38 | -0.05 | 0.00 | -0.00 | 9.68 | 19.11 |
| XW | 20 M | -0.12 | -0.11 | -0.06 | -0.32 | -0.05 | 0.00 | -0.00 | 9.76 | 19.41 |
| XP | 20 M | -0.28 | -0.29 | -0.09 | -0.50 | -0.06 | 0.00 | -0.00 | 9.21 | 17.85 |
| C0L | 20 M | -0.55 | -0.66 | -0.21 | -0.98 | -0.29 | 0.00 | -0.00 | 8.94 | 17.72 |

Per run:

| Arm | Seed | Steps | Steps to Q | Without noise: linear, yaw error; falls by tilt, by a body on the floor | Commands reached | CPU h |
|---|---|---|---|---|---|---|
| C0 | 0 | 20 M | not reached | 0.0145, 0.0473; 0, 0 | 6 of 8 | 3.9 |
| C0 | 1 | 20 M | 10.0 M | 0.013, 0.0605; 0, 0 | 7 of 8 | 3.8 |
| C0 | 2 | 20 M | not reached | 0.0243, 0.0764; 0, 0 | 4 of 8 | 5.2 |
| C0 | 3 | 20 M | 6.9 M | 0.0185, 0.0321; 0, 0 | 7 of 8 | 3.9 |
| C0 | 4 | 20 M | 9.4 M | 0.0097, 0.0284; 0, 0 | 8 of 8 | 2.8 |
| P0 | 0 | 20 M | not reached | 0.0256, 0.1892; 0, 4 | 2 of 8 | 3.0 |
| P0 | 1 | 20 M | not reached | 0.1017, 0.106; 0, 0 | 1 of 8 | 3.5 |
| P0 | 2 | 20 M | not reached | 0.0313, 0.2037; 0, 0 | 2 of 8 | 3.1 |
| P0 | 3 | 20 M | not reached | 0.023, 0.1147; 0, 0 | 5 of 8 | 2.7 |
| P0 | 4 | 20 M | not reached | 0.1017, 0.1022; 0, 0 | 1 of 8 | 3.7 |
| P0 | 0 | 40 M | not reached | 0.0328, 0.0888; 0, 0 | 3 of 8 | 6.6 |
| P0 | 1 | 40 M | not reached | 0.1013, 0.1001; 0, 0 | 1 of 8 | 6.9 |
| P0 | 2 | 40 M | not reached | 0.0208, 0.1002; 0, 0 | 3 of 8 | 5.8 |
| P0 | 3 | 40 M | 31.5 M | 0.0431, 0.059; 0, 0 | 4 of 8 | 5.5 |
| P0 | 4 | 40 M | not reached | 0.1447, 0.3568; 9, 0 | 0 of 8 | 7.3 |
| P0 | 0 | 80 M | 56.8 M | 0.0391, 0.1301; 0, 0 | 2 of 8 | 15.7 |
| P0 | 1 | 80 M | not reached | 0.1013, 0.1001; 0, 0 | 1 of 8 | 13.6 |
| P0 | 2 | 80 M | 43.8 M | 0.0138, 0.0722; 0, 0 | 6 of 8 | 11.7 |
| P0 | 3 | 80 M | 31.5 M | 0.041, 0.0398; 0, 0 | 5 of 8 | 11.6 |
| P0 | 4 | 80 M | not reached | 0.1649, 0.7189; 26, 7 | 0 of 8 | 14.9 |
| P64 | 0 | 20 M | not reached | 0.1032, 0.1117; 0, 15 | 1 of 8 | 4.5 |
| P64 | 1 | 20 M | not reached | 0.1026, 0.111; 0, 0 | 1 of 8 | 3.9 |
| P64 | 2 | 20 M | not reached | 0.1012, 0.1015; 0, 0 | 1 of 8 | 6.1 |
| P64 | 3 | 20 M | not reached | 0.1009, 0.1046; 0, 0 | 1 of 8 | 3.5 |
| P64 | 4 | 20 M | not reached | 0.1011, 0.1039; 0, 0 | 1 of 8 | 6.4 |
| P256 | 0 | 20 M | not reached | 0.1004, 0.1058; 0, 0 | 1 of 8 | 8.1 |
| P256 | 1 | 20 M | not reached | 0.0842, 0.2364; 0, 0 | 1 of 8 | 5.8 |
| P256 | 2 | 20 M | not reached | 0.1011, 0.1147; 0, 2 | 1 of 8 | 6.4 |
| P256 | 3 | 20 M | not reached | 0.0708, 0.2191; 0, 0 | 1 of 8 | 4.4 |
| P256 | 4 | 20 M | not reached | 0.1021, 0.1051; 0, 0 | 1 of 8 | 4.4 |
| W32 | 0 | 20 M | not reached | 0.0954, 0.1565; 0, 0 | 0 of 8 | 6.0 |
| W32 | 1 | 20 M | not reached | 0.1004, 0.1221; 0, 0 | 1 of 8 | 2.9 |
| W32 | 2 | 20 M | not reached | 0.1015, 0.106; 0, 0 | 1 of 8 | 6.4 |
| W32 | 3 | 20 M | not reached | 0.0477, 0.2359; 0, 0 | 1 of 8 | 3.5 |
| W32 | 4 | 20 M | not reached | 0.0859, 0.1782; 0, 0 | 1 of 8 | 3.4 |
| W256 | 0 | 20 M | not reached | 0.1008, 0.1048; 0, 0 | 1 of 8 | 6.0 |
| W256 | 1 | 20 M | not reached | 0.0956, 0.1368; 0, 0 | 1 of 8 | 7.9 |
| W256 | 2 | 20 M | not reached | 0.1023, 0.1279; 0, 0 | 1 of 8 | 4.4 |
| W256 | 3 | 20 M | not reached | 0.0246, 0.1984; 0, 0 | 1 of 8 | 4.2 |
| W256 | 4 | 20 M | not reached | 0.0352, 0.1505; 0, 0 | 2 of 8 | 6.7 |
| L32 | 0 | 20 M | not reached | 0.0295, 0.1764; 0, 0 | 7 of 8 | 5.6 |
| L32 | 1 | 20 M | not reached | 0.1, 0.1611; 0, 0 | 1 of 8 | 5.6 |
| L32 | 2 | 20 M | not reached | 0.0199, 0.0859; 0, 0 | 5 of 8 | 7.4 |
| L32 | 3 | 20 M | not reached | 0.0337, 0.1795; 0, 0 | 2 of 8 | 3.9 |
| L32 | 4 | 20 M | not reached | 0.0219, 0.0976; 0, 0 | 5 of 8 | 6.9 |
| D32 | 0 | 20 M | not reached | 0.0185, 0.1374; 0, 0 | 7 of 8 | 3.3 |
| D32 | 1 | 20 M | not reached | 0.1017, 0.1105; 0, 0 | 1 of 8 | 4.5 |
| D32 | 2 | 20 M | not reached | 0.0301, 0.2404; 0, 0 | 1 of 8 | 6.0 |
| D32 | 3 | 20 M | not reached | 0.0314, 0.2199; 0, 0 | 1 of 8 | 3.4 |
| D32 | 4 | 20 M | not reached | 0.1017, 0.1027; 0, 0 | 1 of 8 | 5.1 |
| N1 | 0 | 20 M | 16.8 M | 0.0249, 0.05; 0, 0 | 6 of 8 | 6.2 |
| N1 | 1 | 20 M | not reached | 0.0264, 0.0673; 0, 0 | 3 of 8 | 5.7 |
| N1 | 2 | 20 M | 13.3 M | 0.0175, 0.0694; 0, 0 | 7 of 8 | 4.4 |
| N1 | 3 | 20 M | not reached | 0.0368, 0.0804; 0, 3 | 4 of 8 | 6.3 |
| N1 | 4 | 20 M | not reached | 0.0672, 0.2837; 0, 0 | 1 of 8 | 4.4 |
| N2 | 0 | 20 M | 5.3 M | 0.0178, 0.0396; 0, 0 | 7 of 8 | 3.6 |
| N2 | 1 | 20 M | 10.0 M | 0.0234, 0.1035; 0, 1 | 5 of 8 | 3.1 |
| N2 | 2 | 20 M | 13.1 M | 0.0225, 0.0677; 1, 1 | 3 of 8 | 6.5 |
| N2 | 3 | 20 M | 18.2 M | 0.0261, 0.109; 0, 1 | 3 of 8 | 3.1 |
| N2 | 4 | 20 M | not reached | 0.0238, 0.061; 0, 0 | 6 of 8 | 4.6 |
| N4 | 0 | 20 M | 3.5 M | 0.0179, 0.0398; 0, 0 | 7 of 8 | 4.9 |
| N4 | 1 | 20 M | 3.9 M | 0.0163, 0.0385; 0, 0 | 7 of 8 | 3.5 |
| N4 | 2 | 20 M | 5.4 M | 0.0122, 0.0474; 0, 0 | 5 of 8 | 4.9 |
| N4 | 3 | 20 M | 5.4 M | 0.0131, 0.0469; 0, 0 | 7 of 8 | 5.8 |
| N4 | 4 | 20 M | 3.9 M | 0.0203, 0.0401; 0, 0 | 7 of 8 | 3.3 |
| ND | 0 | 20 M | not reached | 0.0197, 0.0595; 0, 0 | 6 of 8 | 3.4 |
| ND | 1 | 20 M | 10.9 M | 0.0173, 0.0472; 0, 0 | 7 of 8 | 3.1 |
| ND | 2 | 20 M | 6.9 M | 0.0141, 0.046; 0, 0 | 7 of 8 | 4.4 |
| ND | 3 | 20 M | 12.4 M | 0.022, 0.0548; 0, 0 | 6 of 8 | 4.5 |
| ND | 4 | 20 M | 5.4 M | 0.0155, 0.0465; 0, 0 | 7 of 8 | 6.2 |
| NG | 0 | 20 M | 7.8 M | 0.0251, 0.0393; 0, 0 | 6 of 8 | 6.1 |
| NG | 1 | 20 M | 6.9 M | 0.0182, 0.0436; 0, 0 | 6 of 8 | 4.4 |
| NG | 2 | 20 M | 16.0 M | 0.0269, 0.0593; 0, 0 | 4 of 8 | 3.7 |
| NG | 3 | 20 M | 10.3 M | 0.0182, 0.0579; 0, 0 | 5 of 8 | 4.4 |
| NG | 4 | 20 M | 6.3 M | 0.012, 0.0469; 0, 0 | 7 of 8 | 5.5 |
| R | 0 | 20 M | 5.4 M | 0.012, 0.0408; 0, 0 | 7 of 8 | 6.4 |
| R | 1 | 20 M | 5.4 M | 0.0165, 0.0355; 0, 0 | 4 of 8 | 5.2 |
| R | 2 | 20 M | 4.8 M | 0.0184, 0.0368; 0, 0 | 7 of 8 | 5.0 |
| R | 3 | 20 M | 6.2 M | 0.0263, 0.1163; 0, 0 | 5 of 8 | 3.7 |
| R | 4 | 20 M | 5.4 M | 0.0175, 0.0435; 0, 0 | 7 of 8 | 6.8 |
| XW | 0 | 20 M | 6.3 M | 0.0132, 0.0457; 0, 0 | 7 of 8 | 7.7 |
| XW | 1 | 20 M | 5.4 M | 0.0109, 0.0359; 0, 0 | 7 of 8 | 4.3 |
| XW | 2 | 20 M | 5.0 M | 0.0103, 0.0317; 0, 0 | 8 of 8 | 7.6 |
| XW | 3 | 20 M | 5.4 M | 0.0134, 0.0275; 0, 0 | 7 of 8 | 8.0 |
| XW | 4 | 20 M | 6.3 M | 0.0111, 0.0336; 0, 0 | 7 of 8 | 4.1 |
| XP | 0 | 20 M | not reached | 0.0632, 0.2641; 6, 6 | 4 of 8 | 6.2 |
| XP | 1 | 20 M | not reached | 0.0348, 0.1119; 0, 8 | 1 of 8 | 2.8 |
| XP | 2 | 20 M | 10.9 M | 0.0198, 0.076; 0, 2 | 6 of 8 | 5.8 |
| XP | 3 | 20 M | not reached | 0.0311, 0.0618; 0, 0 | 3 of 8 | 3.7 |
| XP | 4 | 20 M | not reached | 0.0357, 0.0965; 0, 5 | 4 of 8 | 3.2 |
| C0L | 0 | 20 M | not reached | 0.0241, 0.1488; 0, 0 | 0 of 8 | 3.2 |
| C0L | 1 | 20 M | not reached | 0.0155, 0.0845; 0, 0 | 6 of 8 | 3.2 |
| C0L | 2 | 20 M | not reached | 0.0189, 0.0944; 0, 0 | 0 of 8 | 4.1 |
| C0L | 3 | 20 M | not reached | 0.0181, 0.0786; 0, 0 | 4 of 8 | 4.4 |
| C0L | 4 | 20 M | not reached | 0.0159, 0.0752; 0, 0 | 6 of 8 | 5.6 |

Gait diagrams (final policy, mean action, 0.115 m/s forward, 2 s to 4 s; one character per 20 ms, # = foot on the ground), seed 0 of each arm:

```
C0
  FL #################.......#################.......##################.......##################.......##
  FR ................#########...............#########................#########.................########.
  RR ################........#################........#################........#################.......##
  RL ................#########..#.............########.................########...............##########.
P0
  FL ######.##....################....##################...###..################........##############...
  FR ....#############..........#############.........#############..........############...........#####
  RR ######.........##############.........#############..........#############.........##############...
  RL #....###############........############..........##############.........##############........#####
P64
  FL ####################################################################################################
  FR ####################################################################################################
  RR ....................................................................................................
  RL ####################################################################################################
P256
  FL ####################################################################################################
  FR ####################################################################################################
  RR .....#...............#.......#......#.....#.....#.....#.....#.....#......#......#......#......#.....
  RL ####################################################################################################
W32
  FL ####################################################################################################
  FR ####################################################################################################
  RR ####################################################################################################
  RL ####################################################################################################
W256
  FL ####################################################################################################
  FR ####################################################################################################
  RR ####################################################################################################
  RL ....................................................................................................
L32
  FL ###########.....###########....############....############.....###########....############.....####
  FR ##.....###########.....###########.....###########.....###########.....###########.....###########..
  RR .##########......##########......##########......##########......##########......##########......###
  RL ##........########........########........########........########........########........########..
D32
  FL #############..........##############..........#############.........#############...........#######
  FR #..........##############.........###############.........#############.........##############......
  RR ##############......##.###############.......##############.......#..###############......##.#######
  RL #...........##############..........############........###############...........###########.......
N1
  FL #####........###################.........####################.......##.####################......##.
  FR #####################.......###################..........#####################..........############
  RR ####...........##################..........####################.........#######################.....
  RL ..#################..##........##############..............###################.......#...###########
N2
  FL ###########.......###############.......###############.......###############.......###############.
  FR #.......###############.......###############.......###############.......###############.......####
  RR ############.........#############.........#############.........#############.........#############
  RL ..........############..........############..........############..........############..........##
N4
  FL ###########.......################.......###############.......################......###############
  FR .......###############........###############........##############........##############........###
  RR ##########..........#############..........############..........#############.........############.
  RL .........##############.........#############.........##############.........#############........##
ND
  FL ################..........###############################.....###################..........#########
  FR #####........###################...........#############################.......#####################
  RR ....############..............#########################...........################.............#####
  RL ######........###################...........###########################.........##################..
NG
  FL .........################..........#################..........####################..........########
  FR ###########............##############.............####################........######################
  RR ..#......################..#.......###################.......#####################........##########
  RL #############........#.##################.........#####################.........####################
R
  FL .........################.........###################.........##################.........###########
  FR ###########........#################..........###################.........#################.........
  RR .........###############...........###################.........################...........##########
  RL ##########............##############............################............###############.........
XW
  FL #####..........###########..........###########..........###########..........###########..........#
  FR ..##############.......##############.......##############.......##############.......##############
  RR #####..........###########..........###########..........###########..........###########..........#
  RL ....############.........############.........############.........############.........############
XP
  FL #######################..######...################################################..##..############
  FR ###############..#...#........#########################################.....############.......#####
  RR .....................#########..#.#.#.#...........................................#.############..#.
  RL ##....#............#....#######################################..###..#...#...##..###.##....###.####
C0L
  FL #...####...#####...####...#####...####...#####...####...#####...####...#####...####...#####...####..
  FR .####....###....####....###....####....###....###.....###....###.....###....###.....###....###.....#
  RR #..######.######..######.######..######.######..######..#####.#######.#####...######.######..#####..
  RL ...##.....##......##.....##......##.....##......##.....##......##.....##......##.....##......##.....
```
