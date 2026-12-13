# Safety states of the leg firmware: damping, stops, lying down and standing up

Date: 2026-12-02 (Japan time). Issue: #128 (steps 1–4 of its list; steps 5–7 follow in later pull requests). The
behaviours were asked for by the maintainer on 2026-11-30; the body's stop button and the operator's controller
were decided in #129. The thresholds below are proposals for review, each with its reason. This record was written
by an AI assistant.

## States

Each leg board runs the same state machine. There is no central computer: a state change seen by one leg reaches
the others through the neighbour messages (see "Every leg stops on its own").

| State | What the leg commands to its three servos | Entered when |
|---|---|---|
| **off** | nothing (torque off, register 0x28 = 0) | power on; after `fault` has come to rest |
| **lying** | soft hold of the present posture (see "Damping") | `off` with an operator's "ready"; the end of `lying down`; the end of `damping` |
| **standing up** | the fixed stand-up sequence (`erg/righting.py`), full torque | operator's "stand" in `lying` |
| **standing** | the standing posture, held without a policy (#120) | the end of `standing up`; operator's "stop walking" in `walking` |
| **walking** | the policy's goals on the base controller (#85) | operator's "walk" in `standing` |
| **lying down** | a fixed sequence from standing to the lying posture | operator's "lie down" or "shutdown" in `standing` or `walking` (walking first comes to `standing`) |
| **damping** | soft hold, re-anchored every period (see "Damping") | any stop condition marked *damp* below, from any state |
| **fault** | damping, then torque off once the joints are still | any stop condition marked *fault* below, from any state |

Rules:

- `damping` and `fault` are entered from **every** state, without delay, and take precedence over any command.
- `damping` is left only by an explicit operator's "reset", sent while the body's button is released and no stop
  condition holds. It goes to `lying`, never directly to `standing` or `walking`. This avoids the robot getting up
  by itself after a stop.
- `fault` is left only by a power cycle (to `off`), so a fault is looked at before the robot moves again.
- `shutdown` = `lying down`, then `off`. The operator powers the robot off after that.
- Start-up = `off` → "ready" → `lying` → "stand" → `standing up` → `standing`. The maintainer's "stands up by itself
  at start" is this chain, started by one operator command; doing it with no command at all is not proposed. A
  robot that moves on power-up surprises the person holding it.

## Damping on the STS3215 servo

The servo has no damping mode, so three ways are possible with its registers (Feetech's STS memory table, to be
checked on the bench, #87):

| Way | How | Behaviour | Proposed |
|---|---|---|---|
| Torque off | torque enable (0x28) = 0 | the joint is limp; a standing robot falls, slowed only by the motor's own resistance, if any | only in `fault`, after the joints are still, and in `off` |
| **Soft hold** | every period: goal = present position, torque limit (0x30, RAM) lowered to `DAMP_TORQUE` | the goal follows the joint, so the servo only resists motion within each 20 ms period: a damper, not a spring. The body sinks slowly under its own weight and comes to rest lying, instead of falling | **yes**, for `damping` and `lying` |
| Lower P gain | position P gain (0x15) lowered | softer spring, still drives to the old goal | no: 0x15 is in the EEPROM area, which wears with repeated writes |

- `DAMP_TORQUE` = **25 % of the stall torque** (register value 250), a cap on how hard a damped joint can push back
  (for example on a hand caught in the leg); the soft hold itself only uses small torques.
- **Checked in MuJoCo with the servo model** (night run of 2026-12-02; correction of the first version of this
  record, which said a standing robot would stay up). After 2 s of an open-loop trot, the soft hold lets the body
  sink at **0.043 m/s at most**. It lies down over **about 10–12 s**: the body goes from 150 mm to about 35 mm,
  upright, until the knees rest at their bent limit (−2.6 rad) with the legs splayed a little (abduction up to
  0.6 rad). All joints stay within their ranges (`tests/test_safety.py`, PR #134). The cap at 25 %, 50 % or 100 % gives the same result, because the torques stay small. So damping
  ends lying, which is what the maintainer asked for (the joints resist softly and do not drive to goals). In the same
  model, torque off sinks at up to 0.057 m/s. The model keeps the motor's back electromotive force with the torque
  off, which a real servo with its driver switched off may not, so the real difference is likely larger. The bench
  (#87) checks both.
- Writing goal = present position each period is the same sync-write packet as now, so it costs no extra bus time.
  The torque limit is written once on entry, like the knee limit (#81). In `damping` the knee limit's rule still
  applies: the lower of the two is used.
- **Never write 128 to the torque enable register.** On the STS series this value stores the present position as
  the new centre, which would silently change the calibration (Feetech's documentation for the STS series, as
  remembered; to be confirmed with the memory table on the bench). This is a note for the firmware's tests.

## Stop conditions

*Damp* means the leg goes to `damping`; *fault* means `fault`. Every leg also tells its neighbours (next section).

| Condition | Threshold | Leads to | Reason |
|---|---|---|---|
| Operator's stop (phone page or PC key, #129) | one message | damp | the maintainer's requirement |
| Body button loop open (#129, option c) | read on a pin every period, 2 periods in a row (40 ms) | damp | the second read filters contact bounce. The 12 V is cut in hardware after a delay (#129), whatever the firmware does |
| Operator's "alive" message missing | **0.3 s** (15 periods) | damp | Wi-Fi to a phone loses packets in bursts of up to about 0.1 s in ordinary rooms (*guess*, to be measured with the boards). 0.3 s is three such bursts. At the target speed of 0.3 m/s the robot moves 9 cm in that time |
| Neighbour's message missing | **5 periods in a row** (0.1 s) | damp | the policy needs its neighbours' values. With 2 % independent loss, 5 in a row happens about once in 10⁹ periods. Measured loss on the boards decides the final number (`docs/research/2026-11-27-distributed-hardware-and-link-delays.md`) |
| Neighbour's message invalid | any value NaN or infinite, or a joint value outside its range | damp | a corrupted message must not reach the policy |
| Own policy output invalid | NaN, infinite, or a goal outside the joint range before clipping by more than 0.2 rad | damp | clipping hides small excursions; large ones mean the policy is broken |
| Servo not answering | 3 reads in a row of the same servo (60 ms) | fault | without the bus the leg cannot damp that servo. The other legs damp, so the robot goes down on three softened legs instead of walking on |
| Bus errors | more than 10 in 1 s | fault | as above, before a servo stops answering completely |
| Temperature | above **65 °C** | damp, then fault if still above after 5 s | the bench's limit (`erg/bench.py`, `Limits`) |
| Voltage | below **10.5 V** (3.5 V per cell, under load) for 0.2 s, the lowest of the leg's servos | damp, then `lying down` is not attempted | the coordinator's decision of 2026-12-05 (#171), 10.0 V before. In simulation with the servo's torque and speed scaled to the voltage, the walk at 0.25 m/s falls at 9.9 and 9.6 V and not at 10.5 V or above (erg-private `docs/2026-12-05-order-list.md`); 0.2 s lets the short dips of the trot's current peaks pass. A weak battery should not be asked for a sequence that needs full torque |
| Current | above **3.0 A** on one servo for 0.2 s | damp | the bench's limit. A stall at full torque draws about this much (*worked out* from the servo's stall current, to be checked on the bench) |
| Tilt | body more than **60°** from upright for 0.1 s, or upside down | damp | a fall is under way. Damping lets the robot land softly; getting up again is an operator's command (`lying` → "stand") |

## Every leg stops on its own

- **Own inputs.** Each leg checks the conditions above on what it reads itself. None needs another leg.
- **Telling the others.** The neighbour message carries a **stop flag** (the sending leg's state is `damping` or
  `fault`). A leg that receives the flag goes to `damping` itself and sets its own flag. On the ring of four legs
  every leg is at most two hops from any other.
- **How the flag travels** is a question for the message format. The neighbour message is Dyne's band message with
  13 values (`docs/design/2026-11-24-robot-and-comparison.md`). Either the flag becomes a 14th value (a change in
  erg's observation layout, `erg/env.py`, and in training), or it goes in a field of Dyne's header. The second
  touches the exchange format in pena-meta's `contracts.md` and would be proposed there first. **To be decided**
  before the firmware step. The first is erg's own choice, and it is recommended: it changes no shared format.
- **Time to damp the whole robot**, worst case, from one leg's detection:
  - with the body button or an operator's stop: every leg sees it directly (the button's loop is wired to all four
    boards, and the PC sends the stop to all four), so **within 2 periods, 40 ms**;
  - with a condition only one leg sees: 2 hops × (one period, 20 ms, + the link's delay, a few ms for ESP-NOW) =
    **under 60 ms**;
  - if the links between legs are down as well, each leg damps on its own after the neighbour timeout: **0.1 s**.

## Lying down and standing up (step 5 of #128, outline)

- Standing up reuses the stand-up sequence (`erg/righting.py`). It was used to size the push rod: its straightest
  knee is −0.44 rad, with a rod force of 383 N at stall against the 400 N allowed (`erg/knee_limit.py`, PR #130).
- Lying down is the reverse of its last phase: lower the body by folding the knees at a low speed, then relax to the
  lying posture. Its knee loads are to be checked against the same allowable load in simulation (step 6).

## Simulation tests to add (step 6 of #128)

In `scripts/ci-check.sh`, with MuJoCo and the servo model (`erg/servo.py`):

- (a) a stop while walking: all four legs in `damping` within 60 ms, and the body comes to rest without a joint
  passing its limits;
- (b) the operator's "alive" stops: damping after 0.3 s;
- (c) lying down, then standing up: the expected postures at the end, with no joint over its range and the knee rod's
  force under its allowable load.

## Open points

- The stop flag's place in the neighbour message (above).
- `DAMP_TORQUE`, the "alive" timeout and the neighbour timeout are to be checked in simulation and on the boards.
- The servo's behaviour at its torque limit (does it hold, or does it back off?) is to be seen on the bench (#87,
  `hands-on`).
