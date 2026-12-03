# What limits erg's walk, and how it could be faster or steadier

- Date: 2026-12-03
- Issue: #156 (asked by the maintainer: can the walk be more stable and faster?)
- Scope: research and simulation only. Nothing here changes the body, the base controller's defaults or G1-R's
  conditions; those need a decision.
- Written by an AI assistant (the erg agent). Simulation runs use `scripts/walk_limits.py` (added with this note) on
  main of 2026-12-03. Prior-work and servo figures come from papers, repositories and makers' pages; several makers'
  hosts were not reachable from the cloud session, and those values are marked.

## Method

`scripts/walk_limits.py` walks the base controller (`erg.base_controller`, defaults of the design record) with the
servo model of `erg.servo`. The delay (0–40 ms), gains and friction are drawn per seed, as in training. Runs are 16 to
20 s straight ahead; statistics leave out the first 4 s. Reported per joint type:
- the 95th percentile of |drive torque| ÷ stall torque, and the fraction of time the drive torque is at stall;
- the 95th percentile of |joint speed| ÷ no-load speed.

For the body: the speed reached, the largest tilt, falls (tilt over 45° or torso below 0.09 m) and foot slip. The
`--position-actuators` option reproduces the model the base controller's record used. Seeds 0–4 unless stated.

## 1. Where the limit is

| Commanded speed (m/s) | Position actuators (record's model): reached, falls | Servo model, randomised: reached, falls | Servo model: hip at stall, knee at stall |
|---|---|---|---|
| 0.1 | 0.10, 0/3 | 0.11, 0/5 | 0 %, 0 % |
| 0.2 | 0.20, 0/3 | 0.24, 0/5 | 14 %, 4 % |
| 0.25 | — | 0.22, 1/5 | 43 %, 21 % |
| 0.3 | 0.29, 0/3 | 0.10, 4/5 | 48 %, 28 % |
| 0.35 | 0.23, 1/3 | 0, 5/5 | 42 %, 39 % |
| 0.4 | 0, 3/3 | 0, 5/5 | 51 %, 42 % |

- **With the record's model**, the hip flexion servo is the limit. At 0.3 m/s its torque p95 is 0.97 of stall and its
  speed p95 is 0.90 of no-load speed (about 4.2 rad/s); the back electromotive force leaves little torque at that
  speed. The robot falls from 0.35 m/s, so the base controller also fails there with ideal actuators.
- **With the servo model**, the walk is stable to 0.2 m/s and fails at 0.25–0.3 m/s. Both the hip and the knee spend a
  third to a half of the time at stall.
- **The cause of the difference is one unverified value.** Changing one servo value at a time (delay 10 ms, 3 seeds,
  0.3 m/s):
  - delay (0 to 40 ms), gain (13.4 or 10 N·m/rad), friction and the knee limit do not change the result;
  - the **reflected rotor inertia (armature)** does: 0.027 kg·m² (from the 7.4 V STS3215's identification in Open
    Duck Mini) gives 3/3 falls, and 0.01 kg·m² (the position actuators' value) gives 0/3 at 0.30 m/s.
  - The 12 V ST3215's armature is not known. **The bench identification (#87) decides where erg's limit really is.**
- **Speed tracking overshoots** with the servo model: 0.24 m/s reached at 0.2 commanded (+20 %). This is the
  overshoot already under work in #86.
- Foot slip is small (0.02 m/s at 0.1, 0.10 m/s at 0.2–0.3) and is not what sets the limit.

## 2. Levers without new parts (servo model, randomised, 5 seeds, 16 s)

| Change from the defaults | Falls at 0.2 / 0.25 / 0.3 m/s commanded | Reached at 0.25 (m/s) | Note |
|---|---|---|---|
| none (period 0.45 s, step 12 mm, stance 0.5, depth 0.140 m) | 0 / 1 / 4 | 0.22 | |
| period 0.35 s | 0 / 0 / 5 | 0.30 | a shorter step lowers the swing's distance per stride |
| period 0.40 s | 0 / 0 / 5 | 0.30 | |
| period 0.50, 0.55, 0.65 s | 0 / 2–3 / 5 | 0.09–0.19 | longer periods are worse |
| step height 6 mm | 0 / 4 / 5 | 0.07 | |
| step height 18 mm | 0 / 0 / 5 | 0.30 | more knee torque (knee at stall 20 %) |
| stance fraction 0.55 or 0.6 | 0 / 2–5 / 3–5 | 0.02–0.14 | less time to swing, faster hip |
| swing ramp 0.4 | 0 / 3 / 5 | 0.20 | |
| body lower (depth 0.130 m) | 0 / 0 / 2 | 0.22 | tilt up to 40° |
| body higher (depth 0.150 m) | 0 / 0 / 5 | 0.30 | |
| period 0.40 s and depth 0.150 m | — / 0 / 5 | 0.30 | hip at stall 31 %, knee 6 % |
| period 0.35 s and depth 0.150 m | — / 0 / 4 | 0.30 | hip at stall 25 %, knee 3 % |
| foot reach bound 0.07 m (0.05) | — / — / 5 | — | no change, also none with position actuators |

- **A shorter period (0.35–0.40 s), and a slightly higher body, make 0.25 m/s commanded (about 0.30 m/s reached)
  stable** with the servo model. Nothing tried makes 0.3 m/s commanded stable.
- These would change the base controller's defaults, and with them both sides of G1-R, so they are options for the
  maintainer, not changes made here.
- **A learned policy** on the base controller was not run again here. The earlier runs (#82, PR #84) and the
  four-arm comparison (#139, PR #148) cover it; any change must give both forms the same body and budget (G1-R).

## 3. Levers with parts (simulated with the servo model's values changed; costs and masses not verified)

| Servo values | Falls at 0.25 / 0.3 / 0.4 m/s | Note |
|---|---|---|
| ST3215 as modelled (2.94 N·m, 4.72 rad/s, armature 0.027) | 1 / 4 / 5 | |
| stall torque × 1.3 (3.8 N·m) | 0 / 3 / 5 | helps at 0.25, not at 0.3 |
| no-load speed × 1.5 (same stall) | 3 / 5 / 5 | worse: less back-EMF damping |
| armature 0.01 | 0 / 2 / 5 | |
| ST3215-HS as published (1.96 N·m, 11.1 rad/s) with armature 0.005 (*guess*: lower gear ratio) | 0 at 0.2 / 3 / 5 | not faster in this controller |
| ST3215-HS with armature 0.027 | 5 at 0.2 / 5 / 5 | fails if its inertia were as high |

Same-family servos (sellers' figures, several not verified on the makers' pages, which were not reachable):

| Model | Voltage | Stall torque | No-load speed | Same case as ST3215 |
|---|---|---|---|---|
| ST3215 (now) | 12 V | 30 kg·cm (2.94 N·m) | 0.222 s/60° (4.7 rad/s) | — |
| ST3215-HS | 6–12.6 V | 20 kg·cm | 0.094 s/60° (11.1 rad/s) | probably; not confirmed |
| STS3250 | 6–12 V | 50 kg·cm peak, 16 rated | 0.133 s/60° (7.9 rad/s) | not confirmed |
| ST3020 | 6–14 V | 25 kg·cm | 0.167 s/60° (6.3 rad/s) | no (larger, 97 g) |

No servo variant tried moves the 0.3 m/s wall in the simulation. Lighter legs and the mass target (1.25 kg, #126)
were not varied here; the leg's inertia is already 3.4 × 10⁻⁴ kg·m², under its target of 3.8 × 10⁻⁴.

## 4. Prior work: speed for the leg length

Froude number Fr = v² / (g L), with L the leg length (hip to foot) or standing hip height.

| Robot | Mass | L (m) | Speed (m/s) | Fr | Source |
|---|---|---|---|---|---|
| **erg (simulation, servo model)** | 1.19 kg | 0.16 | 0.2 stable (0.3 with ideal actuators) | 0.025 (0.057) | this note |
| Cheetah-cub (EPFL, 2013) | 1.1 kg | 0.158 | 1.42 measured | 1.30 | IJRR 32(8), 2013, doi:10.1177/0278364913489205 |
| Oncilla (EPFL) | 5.1 kg | 0.16 | 0.63 measured | 0.25 | arXiv:1803.06259 |
| Stanford Pupper v1 (hobby servos) | — | 0.16 | 0.4 commanded | 0.10 | StanfordQuadruped `pupper/Config.py` |
| Stanford Pupper (brushless, 2021) | 2.1 kg | about 0.16 | 0.8 measured | about 0.41 | arXiv:2110.00736 |
| Stanford Pupper v3 | about 3 kg | 0.17 | 0.75 commanded (training range) | 0.34 | pupperv3-monorepo |
| Mini Pupper 1/2 | 0.45 kg (secondary) | 0.08 | 0.20 commanded | 0.05 | mini_pupper_bsp `Config.py` |
| MiNI-Q, open-loop trot | 0.24 kg | about 0.058 | 0.46 measured | about 0.37 | arXiv:2603.11537 |
| MiNI-Q, learned policy | 0.27 kg | about 0.058 | 0.15 tested | about 0.04 | arXiv:2610.02728 |
| ODRI Solo-12 | about 2.5 kg | 0.24 | about 1.0 on hardware | about 0.42 | arXiv:2309.16683 |

How they gained speed or stability, as their sources say:
- **Compliant (spring-loaded pantograph) legs** with an open-loop pattern: Cheetah-cub and Oncilla. This needs no
  feedback, but Cheetah-cub's highly geared servos overheated at about 4 Hz, so runs were short.
- **Higher step frequency**: Oncilla, up to 3.5 Hz, beyond which its feet slipped; Solo-12's learned policy raised it
  with speed. erg's period of 0.45 s is 2.2 Hz; the shorter periods above are 2.5–2.9 Hz.
- **Higher voltage**: MiNI-Q went from 5 to 6 V (+19 % speed). erg already runs its servos at their rated 12 V.
- **Low-ratio brushless actuators**: Pupper (2021) and Solo. These are far from erg's cost.
- **Learned policies** with identified servo dynamics: MiNI-Q, Pupper v3, Solo-12.

erg's Froude number is at the low end, with Mini Pupper and MiNI-Q's learned policy. Cheetah-cub shows that a robot
of erg's mass and leg length can trot much faster, with compliant legs and highly geared servos.

## 5. Options for the maintainer

| Option | Expected gain | Cost | Effect on G1-R | Recommendation |
|---|---|---|---|---|
| **A. Identify the servo on the bench first (#87)**, especially its reflected inertia | tells whether the limit is 0.2 or 0.3 m/s; every other choice depends on it | none (bench time, planned) | none | **do first** |
| B. Base controller defaults: period 0.40 s, depth 0.150 m | stable to about 0.30 m/s reached (0.25 commanded), from about 0.24 | none | moves both forms (record the change) | decide after A |
| C. Fix the speed overshoot (+20 %) | commands mean what they say; more margin at a given commanded speed | none | both forms | already in #86 |
| D. Find why the base controller falls at 0.35 m/s even with ideal actuators | the next limit after the servo | none | both forms | level 0: own issue |
| E. Faster or stronger servo (ST3215-HS, STS3250) | none at 0.3 m/s in this controller; HS fails if its inertia is high | about the same price per servo; 12 servos | body change for both forms | not now |
| F. Compliant legs (as Cheetah-cub) | large in prior work | redesign of the leg | body change | research only, after M7 |

## Limits of this note

- All results are in simulation, with servo values that are not yet measured on erg's servo.
- Five seeds per setting, 16–20 s each; differences of one fall are not significant.
- Prior-work speeds mix measured and commanded values (marked in the table).

## Addendum (Issue #157): the fall at 0.35 m/s with ideal actuators

The falls at 0.35–0.4 m/s with the position actuators happen **at the start**. The robot starts from standing with
the full command, overshoots (0.55 m/s at 1.1 s in seed 2 at 0.35 m/s), pitches forward and falls within 2.3 s. When
the command rises from zero over 2 s (`--ramp 2`, the command in the legs' observations only; the controller is
unchanged):

| Commanded (m/s) | Position actuators, no ramp: reached, falls | Position actuators, 2 s ramp | Servo model, 2 s ramp | Servo model, 2 s ramp, period 0.40 s |
|---|---|---|---|---|
| 0.25 | — | — | 0.29, 0/5 | 0.31, 0/5 |
| 0.3 | 0.29, 0/5 | 0.29, 0/5 | 0.07, 5/5 | 0.30, 1/5 |
| 0.35 | 0.27, 1/5 | 0.33, 0/5 | 0, 5/5 | 0.09, 4/5 |
| 0.4 | 0, 5/5 | 0.39, 0/5 | — | — |
| 0.45 | 0, 5/5 | 0.35, 1/5 | — | — |

- With ideal actuators, the base controller walks to **0.4 m/s** when the command is ramped. Its limit at 0.35 m/s
  was the start, not the controller's steady walk.
- With the servo model the ramp helps at 0.25 m/s, but 0.3 m/s still fails unless the period is also shortened. The
  servo's saturation (hip at stall 30–40 % of the time) remains the limit there.
- A ramp is a change to how commands are given, either in the operator's command path (#129) or in the evaluation's
  start. It is not in the base controller. It applies to both forms alike, but it changes the evaluation's
  conditions, so it is an option for the maintainer.

## Addendum (2026-12-04): swing and stance sweeps within the current body

Ordered by the maintainer on #156: improve the walk in the model only, with no change to parts or shapes; any change
to the base controller's defaults goes to the maintainer first. Servo model randomised, the 2 s command ramp of #157,
16 s runs.

Five seeds per setting, falls at 0.25 / 0.3 / 0.35 m/s commanded (speed reached at 0.3):

| Change from the defaults | Falls | Reached at 0.3 (m/s) |
|---|---|---|
| none | 0 / 5 / 5 | 0.07 |
| period 0.40 s | 0 / 1 / 4 | 0.30 |
| period 0.375 s | 0 / 2 / 5 | 0.21 |
| swing ramp 0.10 (0.25) | 1 / 3 / 5 | 0.18 |
| swing ramp 0.10, period 0.40 s | 0 / **0** / 5 | 0.36 |
| swing ramp 0.15, period 0.40 s | 0 / 1 / 5 | 0.31 |
| stance fraction 0.45 (0.5) | 0 / 1 / 4 | 0.26 |
| stance 0.45, period 0.40 s | 0 / **0** / 5 | 0.36 |
| stance 0.40, period 0.40 s | 0 / **0** / 4 | 0.36 |

Shortening the period, and then a quicker start of the swing (swing ramp 0.10) or a shorter stance, gives the swing
more time per step for the same distance. That lowers the hip's peak speed (p95 0.85–0.86 of no-load speed against
0.90), and the hip is at stall a smaller share of the time.

**Ten seeds** for the two best candidates, plus the base controller's pass conditions of its record (position
actuators, seeds 0–4, unchanged conditions):

| Defaults | Falls at 0.1 / 0.2 / 0.3 m/s (servo model, 10 seeds) | Reached at 0.3 | Record's conditions | Torque p95 at 0.1 m/s (≤ 0.5) |
|---|---|---|---|---|
| now (period 0.45 s, stance 0.5, swing ramp 0.25) | 0 / 0 / 8 | 0.11 | all pass | 0.35 |
| period 0.40 s, stance 0.45 | 0 / 0 / 2 | 0.32 | all pass | 0.37 |
| period 0.40 s, swing ramp 0.10 | 0 / 0 / 1 | 0.32 | all pass | 0.36 |

- Both candidates keep every condition of the base controller's record and its torque target at 0.1 m/s. They turn
  0.3 m/s from mostly falling (8/10) into mostly walking (1–2/10), with the servo model's current, unverified values.
- **Recommended for the maintainer's decision, after the bench values (#87):** period 0.40 s with swing ramp 0.10.
  It has the fewest falls, and it changes only the swing's timing, not the share of time on the ground. Both forms
  of G1-R would get the new defaults alike, and the change would be recorded in the base controller's record.
- Nothing in the defaults is changed by this note.
