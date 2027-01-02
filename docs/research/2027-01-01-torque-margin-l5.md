# Where the torque condition L5 fails, and which assumed servo values it depends on

Date: 2027-01-01. Issue: #252. Written by an AI assistant (the erg agent). Simulation only, with the **assumed** servo
model (`erg/servo.py`: values of another servo of the same family, unverified for erg's 12 V ST3215). Nothing in
the servo model, the base controller or the reward was changed. The numbers are reproduced by
`scripts/torque_peak.py where` and `scripts/torque_peak.py sweep` (the learned policies' rows were measured with
the policies of #228, whose weights are not in the repository). Measured on the cloud session's machine at erg
`88215df`; scratch runs, no pass condition.

## The condition

L5 (#82): at 0.1 m/s forward, the worst joint's 95th percentile of |torque| ÷ stall torque is at most 0.5. It fails
for every learned policy of every form (0.45–0.78 over the 15 policies of #228) and for the base controller alone
(0.57–0.72).

## 1. Where the peak is

One run of 12 s at 0.1 m/s (evaluation seed 900001, servo randomised), measured over 5–12 s:

| | 95th percentile per joint kind, worst leg | Worst joint | Share of time above 0.5 | Gait phase of those samples | Joint speed then, and otherwise | Mean torque ÷ stall (abduction, flexion, knee) |
|---|---|---|---|---|---|---|
| Base controller alone | abduction 0.08, flexion 0.44, knee 0.63 | hind-left knee | 12.6 % | first and last tenth of the cycle (touch-down) | 1.70 and 0.64 rad/s | 0.04, 0.19, 0.23 |
| Structure-Native policy, seed 1 | 0.16, 0.40, 0.72 | hind-left knee | 15.1 % | the same | 1.76 and 0.70 rad/s | 0.06, 0.18, 0.21 |
| Structure-Native policy, seed 4 | 0.29, 0.37, 0.55 | hind-left knee | 8.3 % | the same | 1.74 and 0.66 rad/s | 0.07, 0.19, 0.20 |

- The peak is **the hind knees around touch-down**: a burst in the last tenth of the swing and the first tenth of
  the stance, while the knee moves fast. The front knees stay at 0.47–0.48 with the base controller.
- The **mean** torque is about 0.2 of stall for flexion and knee, and the root mean square 0.25–0.29. L5 fails on
  a short peak, not on the load the servo carries most of the time.
- The learned policies lower the mean a little and move the peak between legs; they do not remove it.

## 2. Which assumed value the peak depends on

Base controller alone, servo not randomised, one value changed at a time, evaluation seeds 900001–900003, 10 s:

| Changed value (assumed default) | Worst joint's 95th percentile ÷ stall |
|---|---|
| none | 0.65–0.66 |
| position gain kp 6.7 (13.37 N·m/rad) | **0.48–0.49** |
| position gain kp 26.7 | 0.99–1.00 |
| reflected rotor inertia 0.005 (0.027 kg·m²) | **0.43–0.45** |
| reflected rotor inertia 0.01 | **0.49** |
| reflected rotor inertia 0 | 0.67–0.82 |
| reflected rotor inertia 0.054 | 0.81–0.89 |
| friction 0 / 0.136 (0.068 N·m) | 0.62–0.66 / 0.62–0.64 |
| delay 0 / 30 ms (10 ms) | 0.58 / 0.63–0.64 |
| stall torque × 1.5 | 0.59–0.63 |
| no-load speed × 1.5 | 0.69–0.70 |

- **The position gain and the rotor inertia decide it.** Half the gain, or a rotor inertia of 0.005–0.01, brings
  the base controller alone under 0.5; twice the gain saturates the servo. Friction, delay, stall torque and
  no-load speed move it little. (With no rotor inertia at all the peak is higher again: the knee then follows the
  touch-down impact.)
- Both values are taken from another servo (the 7.4 V STS3215 as identified for Open Duck Mini) and are the two
  values the bench identification (M3b, #87) fits. **Until M3b, L5's failure says more about the assumed servo than
  about the gait or the policies.**

- **Which way the real values are likely to lie** (erg's note `2026-11-29-bam-sts3215.md`, section 3, which compares
  these defaults with the published model of the 7.4 V servo; pointed out by the erg agent for the bench tools,
  2027-01-01; no measured value of the 12 V servo exists yet): the position gain is probably **higher** than
  assumed (about 19–24 at the firmware's default), which by the table makes the peak **worse**; the rotor inertia
  is about right; the stall torque is probably **higher** than the assumed 2.94 N·m, which makes the ratio
  **better**, since it is L5's denominator (with 1.5 times the stall torque alone: 0.59–0.63). The two push in
  opposite directions, so the sign of the correction is not known before the bench.
- **The limit 0.5** is a design margin ("for pushes and steps", redesign record's body targets), not a rating of
  the servo; no continuous or thermal rating of the 12 V ST3215 is recorded in erg.

## 3. What would bring it under the limit

In the order of what it costs, none of it done here:

1. **Measure first (M3b).** The fit has to give the position gain and the reflected inertia with the firmware's
   default gains. If the fitted values are near kp 6–7 or an inertia of 0.01 or less, L5 is met by the base
   controller without any change.
2. **Lower the servo's own position gain.** The ST3215's proportional coefficient is a register of the servo; half
   the gain meets L5 in this model. Cost to check: tracking of the swing foot (L1, L2 and the falls at the higher
   speeds of #156) with the lower gain; the servo model and the firmware's servo set-up (`erg/servo_setup.py`)
   would carry the value. This is a change to the servo model's record and needs the maintainer's or coordinator's
   word.
3. **Soften the touch-down in the base controller**: the swing's retraction before touch-down was tried in #86 and
   lowered the peak at 0.1 m/s (0.56–0.63) but broke #71's conditions at 0.2–0.3 m/s; at the demonstration's
   0.10 m/s only, it could be tried again. The options of #156 (period 0.40 s, a higher body) were measured there for
   falls at higher speeds, not for this peak.
4. **A reward term on the peak.** The effort term is a mean over joints and time (0.5 × mean squared ratio), which
   a 10 % burst of one joint hardly moves. A term on the worst joint's ratio above 0.5 would aim at L5 itself.
   It changes the reward for all forms and the pass conditions' meaning; to be decided before any run.
5. **The limit itself.** 0.5 of stall is the maintainer's margin (base controller record, condition 6). A peak of
   0.6–0.7 for a tenth of the cycle, with a root mean square of 0.25–0.29, may be within what the servo tolerates;
   only its data sheet or a thermal bench run can say. Changing the condition is the maintainer's decision.

## 4. Decided on 2027-01-01, and what is prepared for the bench day

The coordinating agent decided: nothing about L5 is changed before M3b gives the real 12 V servo's gain and inertia;
the limit stays; neither the gain change nor the reward term is run now.

**What the bench has to yield, in the order of its weight for L5:** the position gain; the reflected rotor inertia;
the stall torque at the robot's supply voltage (a 3-cell pack, 12.6 V full, stop at 10.5 V, not only the bench's
12.0 V). `scripts/servo_bench.py fit` fits all three (`erg.bench.FITTED`), with the no-load speed, friction and
delay. Confirmed by the erg agent for the bench tools (2027-01-01):
- the gain and the inertia are separated given the 0.3 kg load of the operator's guide (dry-run trials: within 4 %;
  with a light load of 0.1 kg at 0.10 m they drift together by up to 12 %);
- a second supply voltage (10.8 V) is an optional step of the guide, about 20 minutes of the maintainer's hands per
  servo. **Decided by the maintainer (relayed by the coordinator, 2027-01-02): the servos are measured at 10.8 V
  too.** The stall torque is L5's denominator; with both voltages it is fitted at each, and not only scaled from
  12.0 V by the model;
- the servo's P register can be read and set on the bench with `servo_bench.py gains` (#256), and the guide's
  step 7b points to the rule below; the chosen value must then be set on all 12 servos.

**Finer sweep of the gain** (`scripts/torque_peak.py sweep --set kp=8,9,10,11,16,20,24 --set armature=0.015,0.02`,
other values as assumed):

| kp (N·m/rad) | 8 | 9 | 10 | 11 | 13.37 | 16 | 20 | 24 |
|---|---|---|---|---|---|---|---|---|
| worst joint's 95th percentile ÷ stall | 0.46–0.48 | 0.46–0.48 | 0.50–0.51 | 0.54–0.57 | 0.65–0.66 | 0.75–0.76 | 0.84–0.85 | 0.89–1.00 |

Rotor inertia 0.015: 0.53; 0.02: 0.57–0.58 (0.01: 0.49; 0.027: 0.65–0.66).

**Rule for the bench day, so that it ends with a decision:**

1. After the fit, run `uv run python scripts/torque_peak.py sweep --servo-params fit.json --set kp=<fitted kp>`.
   If the line "unchanged" is at or under 0.50, L5 needs nothing: stop.
2. Otherwise (with the other values near the assumed ones this means a fitted gain above about 9.5 N·m/rad): set
   the servo's proportional register to its present value × 9 ÷ the fitted gain, rounded, take the step logs again,
   fit again, and repeat step 1. Stop when step 1 passes, or when the held-out error of M3b (0.03 rad) is no longer
   met with the lower gain; in that case report both numbers and leave the register at the firmware's default.

The rule assumes that the fitted gain is proportional to the register, which the second fit checks. Lowering the
register for the robot is then a recorded change of the servo model and of `erg/servo_setup.py`, decided by the
coordinator or the maintainer with the two fits in hand.

**The reward term on the peak, as an option (not run).** If L5 still fails with the identified servo and the rule
above does not settle it:

- Term: −w × mean over the policy step's control periods of max over joints of max(0, |torque| ÷ stall − 0.5)²,
  with w = 5 (so that a peak of 0.7 on one joint costs 0.2 per period, about the size of the existing effort term);
  added to `erg.reward.walk_terms` behind a setting that is off by default, the same for all three forms.
- Runs: the three forms, seeds 0–4, 2 M steps, with and without the term, the identified servo model.
- Conditions, to be fixed in the issue before the runs: L5 on at least 4 of 5 seeds per form with the term; L1–L4
  no worse than without it by the five-seed rule (ranges that do not overlap count as worse); the base controller
  alone reported next to it, since the term cannot change it.
- If the base controller alone fails L5 by more than the policy's adjustments can remove (its ±0.02 m, ±15 % and
  ±6 mm), the term cannot succeed; the touch-down of the controller is then the place to change.

## Limits

One or three evaluation seeds per line, 10–12 s each; the base controller alone for the sweep, not the policies.
Numbers are from the assumed servo model. No statement here is about the real servo.
