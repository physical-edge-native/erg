# The base controller's yaw error: hypotheses and pass conditions, written before the runs

Issue #264. Asked for by the coordinator on 2027-01-02 after the film's checks (#260): the base controller alone
misses the turning-rate part of erg's walking target on 6 of its 20 walks (it turns at 0.041 to 0.043 rad/s when
told to walk straight, 0.04 allowed; it reaches 0.235 to 0.238 rad/s of −0.3 commanded, 0.24 needed), and so do the
policies that adjust it. Everything here is simulation with assumed servo values; no training. This text was
written by the erg agent (an AI assistant).

## What is known before the runs

- The base controller already feeds the gyroscope's yaw rate back, proportionally: each leg's stance feet turn at
  `command + YAW_GAIN × (command − gyroscope)`, `YAW_GAIN = 0.5`. There is no integral term for turning (there is
  one for the forward and sideways speed, shared between neighbours).
- In #260's evaluation the drift when walking straight was to the left (positive) in all but one of the failing
  walks, over different evaluation seeds. That points to something systematic, not to the randomised servos.
- One figure was read while writing the script, before this section: the model's centre of mass is 0.3 mm to
  the left of the torso's origin when standing (6.3 mm behind it). No walk had been run.

## Hypotheses and what each predicts

Variants of `scripts/yaw_diagnosis.py`; the base controller alone; evaluation seeds 900001 to 900005; 20 s walks
measured over 5 to 20 s; commands 0.05 and 0.10 m/s straight, 0.10 m/s with +0.3 and −0.3 rad/s, and zero.

1. **Proportional-only feedback leaves a fixed error.** If the robot without feedback turns at `g × command + d`,
   the feedback with gain K gives `(g (1 + K) command + d) / (1 + g K)`. *Predicted:* without feedback ("no
   feedback") the straight drift is larger than now, by a factor of about 1.3 to 1.5, and the ±0.3 turns fall
   further short; with a larger gain ("gain 1.0", "gain 2.0") both errors shrink but do not vanish.
2. **The gait's leg order.** The trot always starts with the same diagonal. *Predicted if this is the cause:*
   starting with the other diagonal ("other diagonal first") reverses the sign of the straight drift.
3. **The model's left-right asymmetry.** *Predicted if this is the cause:* the drift keeps its sign with the other
   diagonal first and is there with nominal servos. With 0.3 mm of offset I expect this to be small.
4. **The randomised servos.** *Predicted if this is the cause:* with nominal servos the straight drift is under
   0.01 rad/s. Given the common sign above I expect this not to be the main cause.
5. **Foot slip.** *Predicted if slip limits the turn:* with the friction doubled and no feedback, the ±0.3 turns
   come closer to 0.3 and the straight drift shrinks.

My expectation, stated so that it can be wrong: 1 and 2 together (a bias from the gait's order that the
proportional feedback reduces but cannot remove); 5 contributes to the turns falling short.

## The change tested

An integral of the turning-speed error, per leg, from the leg's own gyroscope, added to the turning speed of its
stance feet: `turn += I`, `I += YAW_INTEGRAL × (command − gyroscope) × dt`, bounded at ±0.3 rad/s. It is an
option, off by default, so every existing result and the agreement with the firmware stay bit for bit. The legs do
not exchange it (the message format is untouched). Gains tried, fixed now: 0.5, 1.0 and 2.0 per second (1.0 is
the gain of the existing speed integral). **The gain adopted is the smallest of the three that passes**; all three
are reported.

## Pass conditions ("the base controller is repaired")

For the base controller alone with the integral, against the base controller as it is on the same seeds:

- **Y1, turning:** all 20 walks at the four moving commands reach erg's walking target (`erg.env.reached`), also
  under link setting B of #260 (10 % loss, 20 ms delay, jitter up to 10 ms).
- **Y2, no fall:** in those walks, at the zero command, and in every stop-start run with the standing mode, with
  pushes, under A and B.
- **Y3, stop and restart:** F3 and F4 of #260 (at rest at most 0.0115 m/s, stop within 0.02 m; forward speed
  within 20 % over the last 5 s, reached within 2.0 s) under A and B.
- **Y4, smoothness:** the joint targets' mean second difference at most 1.2 times the unchanged base
  controller's on the same seed, in each walk and each stop-start run (the factor of L4 and F5).
- **Y5, standing still:** at the zero command without the standing mode, the yaw rate stays within 0.04 rad/s
  (the integral must not wind up on the gyroscope's noise).
- Reported, not conditions: link setting C; the forward and sideways speeds; the torque; the larger proportional
  gains as the alternative.

If no gain passes, the base controller is not repaired, that is the result, and no second training round starts.

## Limits known now

- A gyroscope with an offset b: the proportional feedback turns part of b into a drift; the integral turns all of
  it into a drift of b. On the robot the offset measured while standing (as the firmware already does for its
  telemetry) must be subtracted before the integral; this is not modelled here beyond the simulation's sensor noise.
- Each leg integrates its own gyroscope; the four integrals can differ. Reported: not measured separately here,
  the walks' checks cover the effect.
- The firmware's base controller is not changed here.

## Results (added 2027-01-02, after the runs; everything above was written before them)

Simulation, assumed servo values, the base controller alone, five evaluation seeds, 375 walks of 20 s and 180
stop-start runs (`scripts/yaw_diagnosis.py`, about 7 minutes on four threads). Ranges are over the five seeds.

### Where the error comes from

| Variant | Straight at 0.10 m/s: yaw rate (rad/s) | +0.3 commanded | −0.3 commanded | Walks reaching the target (of 20) | Falls |
|---|---|---|---|---|---|
| as it is (gain 0.5) | +0.017 to +0.043 | +0.247 to +0.292 | −0.273 to −0.235 | 14 | 0 |
| no feedback | +0.020 to +0.046 | +0.255 to +0.322 | −0.294 to −0.247 | 18 | 0 |
| as it is, nominal servos | +0.037 to +0.044 | +0.282 to +0.287 | −0.256 to −0.245 | 12 | 0 |
| no feedback, nominal servos | +0.034 to +0.046 | +0.300 to +0.308 | −0.281 to −0.268 | 16 | 0 |
| no feedback, other diagonal first | −0.044 to +0.010 | +0.247 to +0.312 | −0.320 to −0.250 | 19 | 0 |
| no feedback, nominal servos, other diagonal first | −0.040 to −0.002 | +0.280 to +0.290 | −0.299 to −0.290 | 19 | 0 |
| no feedback, friction doubled | +0.007 to +0.018 | +0.210 to +0.315 | −0.298 to −0.190 | 17 | 0 |
| gain 1.0 | −0.006 to +0.041 | +0.230 to +0.282 | −0.273 to −0.218 | 14 | 0 |
| gain 2.0 | −0.283 to +0.276 | −0.314 to +0.337 | −0.288 to +0.057 | 3 | 15 of 25 walks |

Against the predictions:

1. **Proportional-only feedback: my prediction was wrong.** Without the feedback the straight drift is the same
   (+0.020 to +0.046 against +0.017 to +0.043), not 1.3 to 1.5 times larger, and the turns are *closer* to ±0.3
   without it. The existing proportional feedback does not reduce the error; in these walks it costs 4 of 20
   walks. Larger gains are worse: at 1.0 the joint targets change about six times as fast (second difference
   0.045 against 0.008), at 2.0 the robot falls in 15 of 25 walks. The feedback acts on a gyroscope signal that
   swings within each step, and a larger gain amplifies that swing.
2. **The gait's leg order: confirmed.** With the other diagonal first the straight drift changes sign (−0.044
   to +0.010; with nominal servos −0.040 to −0.002 against +0.034 to +0.046). The drift is a property of which
   diagonal the trot starts with.
3. **The model's asymmetry: not the cause** (the sign follows the diagonal; the centre of mass is 0.3 mm off).
4. **The randomised servos: not the cause.** With nominal servos the drift is +0.037 to +0.044, not under 0.01.
   They widen the range.
5. **Foot slip: it takes part.** With the friction doubled the straight drift falls to +0.007 to +0.018; the
   turns do not come closer to ±0.3 (they scatter more, 0.19 to 0.32), so slip does not limit the turn as I wrote.

So: the trot's first diagonal gives a turning bias of about 0.04 rad/s that depends on how the feet grip, and the
proportional feedback on the gyroscope does not remove it.

### The integral term

| Gain (1/s) | Link | Straight at 0.10 m/s | +0.3 | −0.3 | Y1: walks reaching the target | Y2: falls | Y4: largest second difference against the unchanged controller | Y5: yaw rate at zero command |
|---|---|---|---|---|---|---|---|---|
| 0.5 | A | +0.001 to +0.010 | +0.295 to +0.303 | −0.307 to −0.297 | 20 of 20 | 0 | 1.07 | at most 0.005 |
| 0.5 | B | −0.008 to +0.002 | +0.295 to +0.300 | −0.307 to −0.300 | 20 of 20 | 0 | 1.14 | at most 0.006 |
| 1.0 | A | −0.002 to +0.001 | +0.297 to +0.304 | −0.304 to −0.300 | 20 of 20 | 0 | 1.10 | at most 0.004 |
| 1.0 | B | −0.006 to −0.000 | +0.298 to +0.302 | −0.307 to −0.301 | 20 of 20 | 0 | 1.15 | at most 0.001 |
| 2.0 | A | −0.003 to −0.000 | +0.297 to +0.302 | −0.305 to −0.301 | 20 of 20 | 0 | 1.07 | at most 0.002 |
| 2.0 | B | −0.002 to +0.002 | +0.298 to +0.303 | −0.304 to −0.301 | 20 of 20 | 0 | 1.19 | at most 0.001 |

Stop-start with the standing mode, 5 seeds, without a push and with a push to each side (Y2, Y3):

| Gain | Link | Falls (15 runs) | Largest stop distance (m) | Forward speed after the restart (m/s) | Largest restart time (s) | Largest second difference against the unchanged controller |
|---|---|---|---|---|---|---|
| unchanged | A / B / C | 0 / 0 / 0 | 0.007 / 0.007 / 0.008 | | 1.0 / 1.3 / 1.4 | 1 |
| 0.5 | A / B / C | 0 / 0 / 0 | 0.009 / 0.008 / 0.007 | 0.100 to 0.107 | 1.0 / 1.0 / 1.4 | 1.02 / 1.03 / 1.05 |
| 1.0 | A / B / C | 0 / 0 / 0 | 0.008 / 0.008 / 0.007 | 0.100 to 0.105 | 1.0 / 1.3 / 1.3 | 1.03 / 1.03 / 1.03 |
| 2.0 | A / B / C | 0 / 0 / 0 | 0.007 / 0.008 / 0.007 | 0.098 to 0.107 | 1.0 / 1.1 / 1.4 | 1.04 / 1.02 / 1.07 |

**Y1 to Y5 pass for all three gains. By the rule written before, the gain adopted is 0.5 per second: the base
controller is repaired, in this simulation.** What got worse, beside what got better: the joint targets change
up to 1.07 times as fast in the walks under link A and up to 1.14 times under link B (for the walks under link B
the reference is the unchanged controller under link A, since it was not run under B; in the stop-start runs the
reference is under the same link). The stop distance's largest value is 0.009 m against 0.007 m.

### What this does not show

- Nothing on a robot. A real gyroscope's offset becomes a drift of the same size with the integral (see Limits).
- The option is off by default; the firmware has no integral. Adopting it there is a separate issue.
- Whether the proportional feedback should be removed: without it more walks reach the target here, but it was
  put in with the base controller (#71) and its own checks use larger commands; not decided here.
- Whether learned policies qualify on the repaired controller: that is a new experiment with its own record.

## Second part: gyroscope offsets the firmware did not remove (conditions written 2027-01-02, before these runs)

Asked for by the coordinator after the results above: how good must the offset correction be? Writing the rules
for the firmware showed a weakness that the runs above could not show, because the simulated gyroscopes have no
offset: **each leg integrates its own gyroscope, and the legs do not exchange the integral.** If the four
gyroscopes' offsets differ, the robot's true turning rate can cancel only their mean; each leg's integral then
moves at `gain × (its offset − the mean)` without end, until the bound of ±0.3 rad/s, and the legs turn against
each other. The speed integrals avoid this by averaging with the neighbours' through the messages; the message
has no free value for a fifth one.

Sizes, from my memory of the LSM6DSOX data sheet and **not checked against it here** (no copy in the repository):
zero-rate level about ±1 degree per second as soldered, change with temperature about ±0.01 degree per second
per kelvin. So: without the standing offset measurement about 1 degree per second (0.0175 rad/s) per leg; with
it, what is left is the drift since the measurement, about 0.2 degrees per second for 20 K.

Variants (`scripts/yaw_offsets.py`; the base controller alone, five evaluation seeds, 60 s walks so that
integrals have time to drift apart, 0.10 m/s straight and with ±0.3 rad/s): the controller as it is; the
integral at 0.5 per second; the same with a decay (`I += (gain × error − I / T) × dt`) of T = 20 s and of T = 5 s.
Offset patterns in degrees per second: none; all legs the same (+0.5, +1, +2, −1); legs apart (+x, −x, +x, −x
for x = 0.05, 0.1, 0.2, 0.5, 1); one leg at 1.

Predictions:

- **All legs the same offset b, pure integral:** the robot turns at `−b` when told to walk straight (the
  integral makes the gyroscope's reading right, not the turning). 1 degree per second gives 0.0175 rad/s, inside
  the walking target's 0.04; 2 degrees per second gives 0.035, at its edge.
- **Legs apart, pure integral:** the integrals drift apart at 0.5 × x per second; for x = 0.2 degrees per second
  that is 0.1 rad/s of disagreement after 60 s, for x = 1 the bound is reached after about 35 s. I expect the
  walk to get rougher and the feet to load the servos more as this grows, and I do not know whether it falls.
- **With the decay,** the disagreement stops at `gain × T × x` (T = 20 s: ten times x, so 0.035 rad/s for
  x = 0.2 degrees per second), and the drift when walking straight is no longer removed completely: I expect
  about one tenth of the uncorrected 0.04 for T = 20 s and about one third for T = 5 s.

Rule, fixed now. A variant is **fit for the robot** when (a) it passes Y1 to Y5 above without offsets (for the
decay variants this is run again), and (b) with legs apart by x = 0.2 degrees per second, over 60 s, all 15 walks
reach the walking target, none falls, and the second difference over the last 10 s is at most 1.2 times the
unchanged controller's without offsets. Among the fit variants the order of preference is: pure integral, decay
20 s, decay 5 s. Reported for every pattern: the drift, falls, roughness, torque; and the largest x each variant
stands. If the pure integral is not fit, the adoption of "0.5 per second, pure" above is withdrawn in favour of
the first fit variant, and round two and the firmware use that one. If none is fit, the integral needs the
legs' agreement through the messages, which is a change of the message format and goes to pena-meta first.

### Results of the second part (added 2027-01-02, after these runs)

Simulation; 660 walks of 60 s, measured over 5 to 60 s; "reached" counts the 15 walks (3 commands, 5 seeds) that
reach erg's walking target; "roughness" is the largest second difference of the joint targets over the last 10 s
against the unchanged controller's without offsets (bound 1.2). No walk fell in any variant.

| Offsets (degrees per second) | As it is: straight yaw (rad/s), reached | Pure integral 0.5: straight yaw, reached, roughness | Decay 20 s: straight yaw, reached, roughness | Decay 5 s: straight yaw, reached, roughness |
|---|---|---|---|---|
| none | +0.010 to +0.016, 14 | −0.000 to +0.002, 15, 1.13 | +0.003 to +0.009, 15, 1.12 | +0.012 to +0.015, 15, 1.11 |
| all legs +0.5 | +0.010 to +0.017, 14 | −0.012 to −0.010, 15, 1.17 | −0.007 to −0.001, 15, 1.16 | +0.003 to +0.014, 15, 1.09 |
| all legs +1 | +0.011 to +0.017, 14 | −0.017 to −0.015, 15, 1.11 | −0.015 to −0.013, 15, 1.07 | −0.007 to +0.009, 15, 1.11 |
| all legs +2 | +0.012 to +0.016, 14 | −0.035 to −0.033, 15, 1.11 | −0.028 to −0.024, 15, 1.16 | −0.018 to −0.014, 15, 1.15 |
| all legs −1 | +0.009 to +0.021, 13 | +0.015 to +0.016, 15, 1.05 | +0.015 to +0.018, 15, 1.04 | +0.015 to +0.021, 15, 1.05 |
| legs apart ±0.05 | +0.011 to +0.017, 14 | +0.000 to +0.002, 15, 1.11 | +0.002 to +0.009, 15, 1.13 | +0.011 to +0.015, 15, 1.08 |
| legs apart ±0.1 | +0.010 to +0.018, 14 | −0.000 to +0.002, 15, 1.13 | +0.003 to +0.009, 15, 1.16 | +0.012 to +0.016, 15, 1.05 |
| **legs apart ±0.2** | +0.010 to +0.017, 14 | −0.001 to +0.000, 15, **1.18** | +0.003 to +0.008, 15, 1.10 | +0.012 to +0.016, 15, 1.07 |
| legs apart ±0.5 | +0.010 to +0.018, 14 | −0.002 to −0.000, 15, 1.45 | +0.004 to +0.007, 15, 1.22 | +0.011 to +0.014, 15, 1.15 |
| legs apart ±1 | +0.011 to +0.015, 14 | +0.004 to +0.008, 15, 1.51 | +0.001 to +0.004, 15, 1.29 | +0.012 to +0.015, 15, 1.11 |
| one leg +1 | +0.010 to +0.017, 14 | −0.001 to +0.000, 15, 1.33 | +0.003 to +0.007, 15, 1.38 | +0.011 to +0.014, 15, 1.15 |

Against the predictions and the rule:

- **All legs the same offset b:** as predicted, the robot turns at −b with the pure integral (−0.016 rad/s at
  1 degree per second, −0.034 at 2). The controller as it is hardly reacts to a common offset.
- **Legs apart:** the walk gets rougher as predicted (1.18 times at ±0.2, 1.45 at ±0.5, 1.51 at ±1 degree per
  second), but it does not fall, the walking target is still reached in all 15 walks, and the servo load does
  not rise (0.70 to 0.76 of the stall torque against 0.69). I did not predict whether it falls; it does not,
  within 60 s.
- **The decay** bounds the roughness as predicted (T = 5 s stays under 1.15 everywhere), and gives the drift
  back: with T = 5 s the straight drift over 60 s is as large as without any integral (+0.012 to +0.015); with
  T = 20 s it is +0.003 to +0.009, more than the tenth I predicted.
- **By the rule written before, the pure integral at 0.5 per second is fit for the robot** (legs apart ±0.2
  degrees per second: 15 of 15 reached, no fall, roughness 1.18 against the bound 1.2) **and stays adopted.** The
  margin is thin, and this is said with the same weight: at ±0.5 degrees per second it is 1.45 times rougher
  than the bound's reference. The decay of 20 s is also fit and has more margin at ±0.2 (1.10), at the price of
  some drift; it is implemented (`yaw_leak`) and not adopted.
- One thing these longer walks show about the first part: the unchanged controller's straight drift over 5 to
  60 s is +0.010 to +0.017 rad/s, less than the +0.017 to +0.043 over 5 to 20 s. Its drift is largest in the
  first seconds of a walk and fades; the 20 s evaluation of #260 sees mostly that first part.

**What the firmware's offset correction has to reach, from these runs** (simulation; the sizes of real offsets are
from memory of the data sheet and need checking):

- the offset common to the four legs: under about 2 degrees per second to stay inside the walking target's
  0.04 rad/s when walking straight; every degree per second left is 0.0175 rad/s of turning, which the
  demonstration's steering would then have to correct;
- the differences between the legs' offsets: within ±0.2 degrees per second to keep the joint targets within
  1.2 times the unchanged controller's roughness; ±0.5 costs smoothness but not the walk;
- so the standing offset measurement is needed (uncorrected offsets of about 1 degree per second per leg
  would be "legs apart ±1"), and after a long warm-up a new measurement at the next stop is worth having. The
  firmware today stops measuring after 10 s of standing in total.

### Decided by the coordinator after these results (2027-01-02)

- The pure integral at 0.5 per second stands, for the film's base controller and for the second training round.
- The gyroscope's yaw rate given to the controller is the offset-corrected one for the proportional term too, in
  Python and in the firmware alike, so that one value means one thing. (The simulation's gyroscopes have no
  offset, so nothing changes in the Python's results.)
- The decay stays as an option in both (`yaw_leak`, 0 = off). **Criterion for a hands-on day, fixed now:** if the
  legs' standing offsets differ by more than 0.2 degrees per second from those measured at the last standstill,
  the decay of 20 s is used (`yaw_leak = 0.05` per second); otherwise the pure integral.

### The gyroscope's data sheet figures (added 2027-01-02, from the firmware's session; not read in the data sheet by this session)

- Zero-rate level: ±1 degree per second typical at 25 °C. Source: STMicroelectronics, LSM6DSOX data sheet
  DS12814, <https://www.st.com/resource/en/datasheet/lsm6dsox.pdf>, as quoted in a web search's excerpt (the PDF
  itself could not be opened by either session).
- Change with temperature: about ±0.01 degree per second per kelvin. Source: an ST community post quoting the
  data sheet, <https://community.st.com/t5/mems-sensors/lsm6dsoxtr-bias-drift/m-p/767155>; not verified against
  the data sheet.

Both agree with the sizes assumed above. What the robot's sensors actually do is measured in the hands-on issue
#271 (each leg's residual yaw rate while standing, at 1 minute and at 10 minutes).
