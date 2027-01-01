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
