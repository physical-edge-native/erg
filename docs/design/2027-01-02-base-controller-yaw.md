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
