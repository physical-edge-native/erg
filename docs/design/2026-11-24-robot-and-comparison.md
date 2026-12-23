# The four-legged robot, and what we compare

Date: 2026-11-24. Issue: #2. Decided by the maintainer; this record was written with an AI assistant.
Background research (parts, prices, prior work) is kept in the maintainer's private notes.

## Decided (2026-11-24)

### (a) Legs: three joints per leg, Feetech STS3215 serial bus servos

- 12 joints in total (hip abduction, hip flexion, knee on each leg).
- Feetech STS3215, 7.4 V class: about 19.5 kg·cm stall torque at 7.4 V, about 0.19 s per 60°, 55 g.
  Each servo reports position (12-bit, magnetic encoder), speed, load, voltage, current and temperature
  over a half-duplex serial bus at up to 1 Mbps.
- A low-cost hobby servo, sold in Japan and abroad. Mass of the whole robot about 1.2–2 kg. (Prices were removed
  on 2026-12-23 under the pena-meta decision of 2026-12-09, #189.)

Why:

- A controller that sees only its own leg needs its own joint angles and loads; servos without feedback leave
  it almost nothing to observe (work on hobby-servo quadrupeds without encoders had to drop joint angles from
  the policy input).
- Three joints per leg is what every quadruped with a learned policy transferred to hardware at scale uses;
  two joints cannot step sideways.
- The STS3215 has public tools for identifying its friction and a MuJoCo model (BAM, Open Duck Mini), which
  matters because a wrong servo model is a known cause of failed transfer.
- Cost is measured, not only minimised: we first compare on a body that works, then measure what is lost on
  cheaper builds.

Other options considered, each cheaper than the choice: two joints per leg with the same servo (no sidestep, less
to observe per leg); three joints with the 13 g Feetech SCS0009 (little torque margin, no friction model); two
joints with SG90 servos without feedback (the cheapest, but nothing for a per-leg controller to see).

### (b) One microcontroller and one IMU per leg, no body computer

- Each leg has its own ESP32-class microcontroller driving its three servos on its own bus, and its own IMU
  mounted where the leg meets the body, so that all four IMUs measure the motion of the body.
- No computer sits in the body.

Why: no central node (each leg is a peer, as in the Physical-Edge Native Architecture); every per-leg
controller in prior work sees the body's orientation; with four IMUs, legs can average their estimates
through messages and carry on when one leg stops. Dyne's `imu-fusion-actor` and its 2026-11-21 hardware
record of several IMUs on one board apply here.

Other options considered: a fifth microcontroller in the body that measures orientation and sends it to all
legs (one IMU, but a star whose centre stops all legs); an IMU on one leg only (cheapest, but that leg becomes
special).

### (c) Which legs talk to which: a parameter, compared in stages

In simulation, the links between legs are a setting, and we compare, on the same body and budget:

1. no messages between legs (coordination only through the body);
2. neighbours only: each leg with the leg beside it and the leg in front of or behind it
   (a ring: front-left – front-right – hind-right – hind-left – front-left);
3. all four legs with each other;
4. one central policy that sees everything.

On the built robot the default is **neighbours only**, following the architecture's rule that regions
exchange values only with neighbours.

Why: where the differences appear along this ladder is itself a result. Prior work found per-leg control with
both neighbours' information as good as or better than central control, but assumed perfect communication;
erg adds message delay and loss.

## Also decided (2026-11-24, proposed and confirmed by the maintainer)

| Point | Decision | Reason |
|---|---|---|
| (d) Message from a leg to its neighbours, once per control step | its body-orientation estimate (gravity direction, 3 values) and angular velocity (3), its foot contact (1), and a short learned vector (4 values); 11 values as one Dyne band message (24-byte header + 8 bytes of count and per-point fields + 88 bytes of values = 120 bytes; corrected on 2026-11-25 in #33, the first version said 112 bytes and left out the count and per-point fields); since #51 each message also carries the sender's gait phase (cosine and sine, 2 values): 13 values, 136 bytes | fits in one ESP-NOW packet (up to 250 bytes); the learned vector lets legs share what they need without fixing it by hand |
| (e) Sensing, without cameras | per joint: position, speed, load; per leg: IMU (accelerometer and gyroscope), foot contact by a microswitch (the cheapest part of the sensing); servo load as a second contact signal | the cheapest reliable contact signal; force pads cost about 10 times more |
| Control period | 20 ms (50 Hz) | reading three servos takes well under 1 ms at 1 Mbps (to be measured); ESP-NOW round trips are a few milliseconds |
| The central policy on hardware | one microcontroller with all 12 servos on its bus, no radio | this is how a conventional small robot is built; it is the honest baseline, with no message delay |
| Link between leg controllers | decided after measuring on boards; candidates: ESP-NOW (direct between devices, no access point), Wi-Fi UDP (what Dyne uses now), CAN (wired, fixed delay) | in simulation, delay and loss are parameters from Dyne's seeded virtual network, so the choice does not block #4 and #5 |
| Microcontroller | XIAO ESP32S3 for now (low-cost; single-precision floating-point hardware); first measure the inference time of Dyne's `mlp-actor` on the ESP32 boards already used for Dyne | Dyne's `mlp-actor` computes in double precision, which every ESP32 does in software, and runs interpreted; if it does not fit in 20 ms, propose single-precision variants to Dyne (Dyne issue #71) |
| Policy network | small ReLU networks, the same weights shared by the four legs (with a leg identifier as input) | ReLU keeps the WebAssembly output bit-exact with the Python reference; sharing weights is common in prior work and cuts training cost |

## What we measure (f), and how results are accepted

All numbers are reported per configuration of (c), with the same training budget (environment steps) and at
least 5 training seeds each; we report the mean and the spread, never the best seed alone.

- **Walking**: speed-tracking error at commanded forward, sideways and turning speeds; falls per minute;
  the same on uneven ground not seen in training.
- **Faults**: message loss (0–30 %), message delay (0–2 control steps, with jitter), one leg's controller
  stopping (its leg holds its last position) and coming back, following Dyne's leave/rejoin rules.
- **Computation**: parameters and multiply-adds per controller; inference time measured on the
  microcontroller.
- **Communication**: bytes per control step per leg and for the whole robot.
- **Training**: environment steps and CPU hours until a set walking speed is first reached.

Acceptance of the tools themselves (not of a "winner"):

- a controller's WebAssembly output equals the Python reference bit for bit (ReLU networks);
- the same seed gives identical simulation outputs on every run;
- tolerances for comparing simulation with hardware are written down before the hardware runs, with their
  grounds.

## (g) Cost

- Parts cost of the robot, recorded from actual purchases (the receipts themselves stay private).
- CPU hours to train, on the stated machine (22 threads).
- Computation per control step on the microcontroller.
- A target price for the robot is **not set for the first robot**; the maintainer sets it after the actual
  cost of the first build is measured.

## URDF (2026-11-28, Issue #52)

Decided by the maintainer (2026-11-26): the MJCF model stays the single source, and the URDF is generated from it
by a script, so that changes to the model cannot leave the two out of step.

- `scripts/make_urdf.py` (code in `erg/urdf.py`) reads `models/quadruped.xml` with MuJoCo's model specification and
  writes `models/quadruped.urdf`, which is committed so that users of Isaac Lab and other tools need not run it.
  The numbers are copied as written in the MJCF, not recomputed.
- `tests/test_urdf.py` checks that the committed URDF is what the script writes, and that MuJoCo, loading the URDF,
  finds the same bodies, masses, centres of mass, inertias, joints (names, order, ranges, axes, damping, friction
  loss) and, in the standing posture, the same foot positions as the MJCF, all bit for bit. No tolerance is needed.
- Effort limit = the servo's stall torque (the actuators' force range); velocity limit = the servo's no-load speed.
  Both are the seller's values for the 12 V servo, to be replaced after the bench identification (#87).
- Capsules become a cylinder with a sphere at each end (URDF has no capsule); boxes and spheres are kept.

What the URDF does not hold, so the MJCF stays the description used for training:

| Not in the URDF | Where it is in the MJCF | What a URDF user does |
|---|---|---|
| The floating base | the free joint of `torso` | add a floating base in the simulator (the root link `torso` has no joint) |
| Sensors: IMU sites above each hip, foot touch sensors, joint and actuator sensors | `<site>` and `<sensor>` elements | define them in the simulator, from the positions in the MJCF |
| Position actuators and their gain | `<actuator>` (gain 10 N·m/rad, force range) | set the joint drives in the simulator |
| Joint armature (reflected inertia of the servo's gears; an estimate) | `<default><joint armature>` | set it in the simulator if supported |
| Contact settings: friction, which parts touch which | `<geom>` `friction`, `contype`, `conaffinity` | set them in the simulator |
| Simulation options: time step, integrator, the floor | `<option>`, the floor geom | the simulator's own settings |
