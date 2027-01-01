"""The leg board's own guard on its servo goals (Issue #242): a joint-range clamp and a stall rule, the same in the leg
firmware's guard.c (tests/test_leg_guard.py, bit for bit). Proposed by an AI assistant from the MuJoCo model;
**every number is to be checked on the bench**.

Why: the firmware accepts goals in the model's whole joint range (JOINT_LO, JOINT_HI), which is wide for the righting
sequence (abduction +-2.6 rad). In about half of the extreme poses a leg presses against the torso or its holders
(the check of 2027-01-01). Outside the righting sequence, no motion the robot uses needs them.

1. **Clamp.** Every goal the leg commands (standing up, standing, walking) is clamped to GOAL_RANGE, the range the
   motions use plus a margin, chosen so that no pose inside it touches the torso in the model:
   - used, from the base controller's walks at twelve commands up to erg.env.COMMAND_MAX (three seeds each, servo
     model randomised), the standing posture, the crouch and the righting sequence's folded legs: abduction -0.22 to
     0.21 rad, hip flexion 0.43 to 1.30, knee -2.50 to -1.24;
   - chosen: hip flexion 0.23 to 1.40, knee -2.60 (the model's end) to -1.05; abduction inwards at most 0.15 on the
     front legs and 0.35 on the hind legs, outwards at most 0.30. The front legs' inward limit is tighter than the
     walks reach (0.22, in fast turns): from about 0.2 inwards with the hip flexed, the front thigh presses the torso
     in the model (up to 2 mm at 0.22);
   - checked: no contact with the torso, the battery tray or the holders in 4,000 random four-leg poses inside the
     range, nor on a 9 x 9 x 9 grid of each leg (the others standing).
   The soft hold (goal = present position) is not clamped: it follows the leg wherever it is. A joint already
   outside the range (at power-on, or after a fall) does not jump: on "stand", the ramp to the standing posture
   starts from where the joint is, with the range widened to include that start (`clamp_from`), so it moves in
   slowly at the ramp's speed (the coordinator's addition of 2027-01-01).
2. **Stall.** A joint whose servo reads |load| >= STALL_LOAD (in the servo's own units, 0-1000) while
   |speed| < STALL_SPEED (steps per second) for STALL_PERIODS control periods in a row means the leg is pushing
   against something and not moving: the leg damps (reason SERVO_STALLED, a new leg_state reason code). In the model,
   walking and standing up never come near it (tests/test_leg_guard.py).

Written with an AI assistant.
"""

from __future__ import annotations

from erg import robot

# per leg (robot.LEGS order) and joint (abduction, hip flexion, knee): (low, high) in rad
_INWARD = {"F": 0.15, "H": 0.35}
OUTWARD = 0.30
FLEX_RANGE = (0.23, 1.40)
KNEE_RANGE = (-2.60, -1.05)


def _abd(leg: str) -> tuple[float, float]:
    # positive abduction moves a left leg outwards and a right leg inwards (erg.righting's sign convention)
    return (-_INWARD[leg[0]], OUTWARD) if leg[1] == "L" else (-OUTWARD, _INWARD[leg[0]])


GOAL_RANGE = tuple((_abd(leg), FLEX_RANGE, KNEE_RANGE) for leg in robot.LEGS)

STALL_LOAD = 900  # of 1000: 90 % of the servo's maximum torque
STALL_SPEED = 65  # steps per second: about 0.1 rad/s
STALL_PERIODS = 25  # 0.5 s
SERVO_STALLED = 12  # leg_state reason code (added with #242)


def clamp(leg: int, joint: int, q: float) -> float:
    lo, hi = GOAL_RANGE[leg][joint]
    return lo if q < lo else hi if q > hi else q


def clamp_from(leg: int, joint: int, q: float, start: float) -> float:
    """The clamp for the ramp to the standing posture from `start`, the joint's angle when "stand" was commanded:
    the range widened to include `start`. A joint that stands outside the range at power-on or after a fall does
    not jump to the nearest end; the ramp brings it in slowly, and only when the operator commands "stand"."""
    lo, hi = GOAL_RANGE[leg][joint]
    lo, hi = min(lo, start), max(hi, start)
    return lo if q < lo else hi if q > hi else q


class StallWatch:
    """Counts the control periods in a row in which any of the leg's joints is stalled."""

    def __init__(self):
        self.count = 0

    def step(self, loads, speeds) -> bool:
        """loads, speeds: the three servos' raw readings. Returns True once the stall has lasted STALL_PERIODS."""
        stalled = any(abs(l) >= STALL_LOAD and abs(s) < STALL_SPEED for l, s in zip(loads, speeds))
        self.count = self.count + 1 if stalled else 0
        return self.count >= STALL_PERIODS
