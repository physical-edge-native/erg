# Standing mode: at a zero command finish the step, put four feet down and hold

Date: 2027-01-01. Issue: #254. Decided by the coordinating agent on 2027-01-01 (an addition, off by default; the
controller that the comparisons use, L1–L5 and the ablations are untouched). Written by an AI assistant (the erg
agent). The conditions below were committed before the first run with the mode on.

## Why

At a zero command the base controller steps in place and the torso sways; the check "speed at rest" of the
stop-and-start schedule fails for every form (#228). For the demonstration the robot waits for a person: stepping
in place looks like a fault, and it costs torque and heats the servos.

## The mode

- A command asks to stand when its speed is under 0.005 m/s and its turning under 0.01 rad/s
  (`erg.base_controller.stand_requested`).
- **Each leg decides for itself from what it has**: while asked to stand, it goes on with its step as usual until
  its foot is on the ground in its stance; from that control period it holds its joint targets, stops its gait
  clock, and keeps sending its last message. When the command moves again it goes on from where it stopped; the
  clocks' coupling brings the legs back into the trot.
- A policy's adjustments are not used by a leg that holds.
- **Who asks.** On the robot the velocity command and the mode come in the command messages (#229); in the
  Structure-Native form the global model's device passes them on and the legs follow. A leg that no longer hears the
  global model still has its last command and the stop rules of the supervisor (#233); asked to stand, it finishes
  its own step and holds, with nothing needed from the others. In the simulation both ways give each leg the same
  request, so one code path is tested; what differs on the devices is only where the request comes from.
- Off by default: `LegController.step(..., stand=False)` and `erg.base_controller.run(..., standing=False)` are the
  controller as before, bit for bit (the existing tests, and a new one).

## Conditions, fixed before the runs

With `scripts/stop_start.py --standing` on the fifteen policies of #228 and the base controller alone, five
evaluation seeds each (walk 8 s at 0.10 m/s, zero command for 4 s, walk again 8 s):

1. **N1** no fall in the 105 runs (16 policies and variants as before).
2. **N2** at rest: the mean size of the velocity over 10–12 s is at most 0.0115 m/s (T2 of #228, unchanged).
3. **N3** measured, and reported as a failure if worse: stopping distance at most 0.10 m; walking again (speed
   averaged over 1 s within 20 % of 0.10 m/s) within 3 s of the command.
4. **N4** a push while standing: sideways 3 N for 0.1 s on the torso (the size of the base controller record's push
   check), to the left and to the right, 2 s after the stop command: no fall, and 2 s later the speed is again at
   most 0.0115 m/s. Reported: how far the torso is moved.
5. **N5** held torque while standing (10–12 s): every servo's mean |torque| at most 0.5 of stall (L5's limit);
   reported next to the same measure while stepping in place without the mode.
6. T3 (walks again within 20 % over 15–20 s) and T4 (smoothness over the schedule at most 1.2 times the base
   controller's **with the mode on**) as in #228.

A failure of any of these is reported as it is; the mode is then not offered to the demonstration until it is met
or the coordinator decides otherwise.

## Results (2027-01-01)

Nothing in the conditions was changed after the runs. `scripts/stop_start.py --standing` at erg `1c08f40` on the
cloud session's machine, with the fifteen policies of #228 (trained without the mode, at `43a7e05`) and the base
controller alone: 105 runs of the schedule and 210 with a push. Simulation only, assumed servo model.

| Condition | Result |
|---|---|
| N1 no fall | **met**: 0 falls in 105 runs |
| N2 speed at rest ≤ 0.0115 m/s | **met** by every policy (with the push runs: at most 0.0012 m/s) |
| N3 stopping distance ≤ 0.10 m, walking again within 3 s | **met**: 0.001–0.010 m, all four legs hold within 0.12–0.42 s of the command; walking again within 1.0–1.3 s |
| N4 push of 3 N for 0.1 s while standing, each side | **met**: 0 falls in 210 runs; the torso is moved by less than 0.001 m; at rest again at once |
| N5 held torque ≤ 0.5 of stall | **met**: the most loaded servo's mean is 0.10–0.13 |
| T3 walks again within 20 % | met by every policy |
| T4 smoothness over the schedule ≤ 1.2 × the base controller's | **not met by 4 of the 15 policies**: Structure-Native seeds 0 and 3 (both also with the global model absent), per-leg seed 4, whole-body seed 4; the same seeds that fail L4 or T4 without the mode |

For comparison, without the mode (#228): the robot moves 0.03–0.09 m after the stop command and its speed at rest is
0.013–0.061 m/s; the most loaded servo's mean torque while stepping in place is 0.22–0.28 of stall (base
controller and one policy of each form), against 0.10–0.13 while standing.

- In the Structure-Native form the results are the same with the global model and with it absent: each leg stops on
  its own.
- The policies were trained without the mode and never saw a leg hold; they walk again all the same, because a leg
  that holds does not use the policy and the gait starts from the base controller's own clocks.
- **Limits.** Flat ground, one speed (0.10 m/s), a stop of 4 s, one push size; the assumed servo model, in which a
  held joint has no backlash. The legs hold whatever posture they stopped in (two legs may have stopped mid-stance),
  not a centred standing posture; on the robot a long wait may call for moving to the standing posture, which is not
  done here. The leg firmware does not have the mode yet.
