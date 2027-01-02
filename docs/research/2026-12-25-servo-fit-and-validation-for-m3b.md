# Fitting and validating the servo model for M3b

- Date: 2026-12-25
- Issue: #211 (milestone M3b in #109, option A; the bench run is #87)
- Status: research note, written by the erg agent (an AI assistant). Nothing in it is measured on erg's servos, and it
  changes no code or model; the decisions recorded in sections 3 and 4 were made by the coordinating agent on
  PR #212. Sources were not re-read for this note: the prior work is cited from erg's
  earlier note on BAM (`2026-11-29-bam-sts3215.md`) and from the well-known papers named below.

## Question

M3b passes when:
- the servo model of `erg/servo.py` is fitted on step and chirp logs at two loads;
- on **held-out** logs (one step and one chirp not used in fitting) it reproduces the position with an RMS error of
  at most 0.03 rad;
- it starts moving within one log sample of the measured start.

The bench plan (`docs/design/2026-11-27-servo-model.md`) and the fit (`erg/bench.py`, `scripts/servo_bench.py fit`)
exist. Will these tools test those conditions in February as they stand? And what should be ready if the model's
structure does not fit?

## 1. The pass conditions against the existing tools

| Condition | What exists | What is missing |
|---|---|---|
| Fitted on step and chirp logs at two loads | `fit` takes several logs, each with its rig (arm length and mass) in its header; the full schedule has steps of 0.1–1.0 rad, chirps of 0.5–10 Hz and ramps | Nothing for the fit itself. The operator's guide should name the two loads, for example the bare arm and the arm with the 0.3 kg mass, so that the gravity torque covers a good part of the torque the trot needs (to be checked against the servo-model record's body targets) |
| Held-out RMS ≤ 0.03 rad | `fit` prints the RMS over **the logs it fitted** | A `validate` command: simulate the fitted parameters on logs that were not fitted, and print the position RMS per log and per segment kind. A split rule written before the run: for example, from each load the second repeat of the steps and the 0.2 rad chirp are held out (the full schedule repeats its steps twice, so a split by repeat keeps both kinds in both halves) |
| Start of motion within one log sample | the delay is fitted by a search over whole simulation steps (2 ms) | A measure of the start of motion: for each small step of the delay experiment, the first logged sample whose position differs from the hold by more than one position step (0.0015 rad). Compare the measured and the simulated sample number, per step |
| Results labelled | `fit --out` writes the parameters as JSON | the log files' hashes and the split, in the same JSON, so the table in M8 can be traced to its logs |

A dry run checks each missing piece without hardware, as `scripts/servo_bench.py dry-run` does: simulate a servo with
known parameters, hold out part of its log, and check that the held-out RMS and the start-of-motion check pass. A
second dry run, with a servo whose friction depends on the load (see 2), should **fail**, so the check shows it can
catch a wrong structure.

## 2. If the model's structure does not fit

erg's model is the usual position servo: delay, PD loop, clipped drive, back electromotive force, Coulomb friction,
armature. The prior work suggests these extensions, cheapest first:

1. **Target rate limit.** BAM's STS3215 model (Duclusaud et al., arXiv:2410.08650; erg note of 2026-11-29) limits how
   fast the servo's firmware moves its internal target. Large steps then rise as a ramp before the drive saturates.
   A wrong stall torque or no-load speed with the right rate limit reads like this: large steps miss while small
   steps and chirps fit. That pattern points to the extension. It is one parameter.
2. **Load-dependent friction.** BAM's extended friction models (its m2–m6) add friction that grows with the load
   torque, plus Stribeck terms (higher friction near zero speed). This shows as an error that grows with the load:
   the bare-arm logs fit and the loaded ones do not. Two loads are the least that can show it; a third load in the
   rig (no extra cost: a second mass on the same arm) would show whether the growth is linear.
3. **Backlash.** A dead band at reversals in the slow ramps and the small-amplitude chirp. The ST3215's metal gears
   probably keep it under a few position steps. If it is larger, it belongs in the model as a dead zone, since the
   policy sees the joint angle at the output.
4. **A learned actuator model.** Hwangbo et al. (Science Robotics, 2019, ANYmal) trained a small network from the
   history of position errors and speeds to the torque, because their series-elastic actuators did not fit an
   analytic model. erg would only need this if 1–3 fail. It also changes what the simulator runs at every step, so
   it would be a decision for the coordinator, with its own issue.

Tan et al. (RSS 2018, Minitaur) is the usual reference that the actuator model and the latency matter most for
sim-to-real transfer of a small, cheap legged robot. Their gains came from an identified linear motor model plus
the measured latency, before any learned parts. This supports spending the February days on the identification and
the validation first.

## 3. Training randomisation from the bench data

`ServoParams` now randomises the delay in 0–40 ms, and kp, kd and friction by ±20 %. These are assumptions. After
M3b, each range can come from one of three sources:
- **unit-to-unit spread:** the plan fits one servo fully and checks two more. Three servos are too few for a spread,
  but enough to see whether the units differ by more than the fit's own error;
- **the fit's uncertainty:** the change in each parameter when the fit is repeated on each half of the split;
- **conditions the bench cannot hold constant on the robot:** temperature after minutes of walking, and the supply
  voltage (next section).

**Decided by the coordinating agent on 2026-12-25 (level 1, on PR #212):** each randomised parameter's range is
the fitted value ± max(2 × the spread over the three servos, the change between the two halves of the split). For
kp, the range is at least the assumed ±20 % until the robot's own data exist; that also keeps the M7a re-training
close to the assumed setup that the rehearsal (#202) used.

## 4. Supply voltage

The bench supply runs at 12.0 V. The robot's 3S battery gives about 12.6 V full, 11.1 V nominal and 10.5 V at the
firmware's stop (#171). The earlier note on voltage sag (2026-12-08) also expects about 0.5–1 V of drop under the
trot's current.

For a DC motor driven at full voltage, the stall torque and the no-load speed both scale about linearly with the
voltage. Between 12.0 V and 10.5 V that is about 12 % less of each. The torque margin (L5 of M7a) is the condition
most affected.

Two options:
- (a) Run the bench at two voltages, 12.0 V and about 10.8 V. The supply is adjustable, so this needs no new parts,
  but it costs about 20 more minutes of the maintainer's time per servo. Fit the stall torque and no-load speed at
  each, and randomise them over the battery's range in training.
- (b) Fit at 12.0 V only and scale by the voltage in the model.

(a) would check the scaling that (b) assumes. Because (a) takes the maintainer's time, the choice is theirs; the
coordinator has asked them. **Until they answer, the bench plan uses (b) by default and lists (a) as an optional
extra step** (coordinating agent, 2026-12-25). **Decided 2027-01-02: (a)**, the bench also runs at 10.8 V (the
maintainer, through the coordinating agent; the torque margin's dependence on the stall torque, #253, is one reason).

## Follow-up issues

1. `servo_bench.py validate`: held-out RMS per log and segment kind; start-of-motion check; log hashes and split in
   the JSON; dry runs that pass for the right structure and fail for load-dependent friction.
2. Optional target rate limit in `erg/servo.py`, off by default (no change to the current model's results), so
   that February can turn it on without new code.
3. Operator's guide (#87): two loads named, the held-out split rule, and the second supply voltage as an optional
   step.

The coordinating agent asked for them in this order, one issue and one pull request each. Each is small and needs
no hardware. None changes the model used in training until the bench data exist.
