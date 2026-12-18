# Leg proportions of body L1: thigh and shank lengths (and, to come, the knee direction)

- Date: 2026-12-14
- Issue: #124 (opened at the maintainer's request on 2026-11-29). The coordinator decided on 2026-12-13 to run the
  study as proposed there: keep the current values if they lie in the good region and write the reasons, otherwise
  decide the change from the table.
- Status: part 1, the lengths, and part 2, the knee direction. Simulation only; nothing here is measured on hardware.
- Written by an AI assistant (the erg agent). Reproduce with `uv run python scripts/leg_proportions.py` and
  `uv run python scripts/knee_direction.py`.

## Method

The body targets of the redesign record (`erg/body_targets.py`) were computed for thigh lengths 80, 90, 95, 100 and
110 mm and shank lengths 80, 90, 100 and 110 mm, on `main` at model revision 2 (body 1.326 kg).
- The standing foot depth stays at 140 mm (`design.STAND_DEPTH`), so the body height is comparable and the standing
  knee angle changes with the lengths.
- The printed thigh and shank links' masses scale with their lengths, and the push rod's with the rod's length. The
  servos, feet and torso are unchanged. This is an assumption: the real parts would be redrawn.
- Torques and joint speeds are measured in the redesign record's trot at 0.2 m/s, with the model's position
  actuators.

## Results

Thigh/shank in mm; torque as a fraction of the stall torque; speed as a fraction of the no-load speed. **Bold** is
the current design.

| Thigh/shank | Mass (kg) | Trot torque p95 / max | Trot joint speed p95 | Leg inertia (kg·m²) | Stand-up torque | Standing knee | Targets missed |
|---|---|---|---|---|---|---|---|
| 80/80 | 1.299 | 0.51 / 0.58 | 0.98 | 2.65e-4 | 0.24 | −58° | CoM offset x, torque p95, speed |
| 80/100 | 1.309 | 0.47 / 0.54 | 0.68 | 2.89e-4 | 0.24 | −78° | speed |
| 90/90 | 1.315 | 0.44 / 0.50 | 0.68 | 3.08e-4 | 0.21 | −78° | speed |
| 90/100 | 1.320 | 0.44 / 0.50 | 0.60 | 3.20e-4 | 0.22 | −85° | speed (0.601) |
| 90/110 | 1.325 | 0.44 / 0.49 | 0.59 | 3.31e-4 | 0.24 | −92° | none |
| 95/90 | 1.320 | 0.43 / 0.48 | 0.64 | 3.25e-4 | 0.21 | −81° | speed |
| **95/100** | **1.326** | **0.43 / 0.48** | **0.57** | **3.38e-4** | **0.21** | **−88°** | **none** |
| 95/110 | 1.331 | 0.44 / 0.49 | 0.56 | 3.49e-4 | 0.23 | −94° | mass |
| 100/90 | 1.326 | 0.41 / 0.46 | 0.60 | 3.43e-4 | 0.21 | −85° | speed (0.601) |
| 100/100 | 1.331 | 0.42 / 0.47 | 0.54 | 3.57e-4 | 0.20 | −91° | mass |
| 110/100 | 1.342 | 0.40 / 0.45 | 0.50 | 4.01e-4 | 0.20 | −96° | mass, leg inertia |

Targets: mass ≤ 1.33 kg; trot torque p95 ≤ 0.5 and max ≤ 0.8; trot joint speed p95 ≤ 0.6; leg inertia ≤ 3.8e-4;
stand-up ≤ 0.9. The tipping angle (35.5–36.1°, target ≥ 34°) and the height over half the width (all ≤ 1.39) are
met everywhere and left out of the table. The full grid is in the script's output.

## Reading

- **Two targets bind, from opposite sides.**
  - The **joint speed** limits short legs: the same stride at a shorter leg needs faster joints, and below about
    100 mm of shank the trot's p95 passes 0.6 of the no-load speed.
  - The **mass**, and further out the **leg inertia** at the hip, limits long legs. Longer printed links and rod add
    mass at the end of the leg.
  - Torque is not binding anywhere in the grid except 80/80.
- **The current 95/100 mm meets every target**, with small margins on both sides: speed 0.57 against 0.6, and mass
  1.326 against 1.33 kg.
  - Of the grid's neighbours only 90/110 also meets them all, with less speed margin (0.59).
  - 100/90 and 90/100 miss the speed target by 0.001.
  - 95/110 and 100/100 miss the mass target by 1 to 6 g.
- **So the lengths are kept**: within the targets, the current pair sits in a narrow band between joint speed and
  mass, and no pair in the grid improves both. This is the written reason that #124 asked for. The values first came
  from the first body; this study shows they also suit the redesigned one.
- What would move the band:
  - a faster servo or a shorter stride widens it towards short legs;
  - a lighter link material widens it towards long legs.
  - The servo identification (#87) may change the speed limit, and the check is repeated then with the same script.

## Not covered (limits)

- Collisions of longer or shorter parts with the torso, and the stand-up and roll-over sequence's geometry: the CAD
  checks run only at the current lengths.
- The push rod's buckling at other lengths (`erg/knee_limit.py` assumes the current rod).
- The base controller's walking quality (falls, tracking) at other lengths: only the redesign record's trot targets
  are computed.

## Part 2: the knee direction (2026-12-14)

### Method

Four arrangements were compared on the same body targets, at the current lengths (95/100 mm) and model revision 2.

- A leg whose knee bends forwards is modelled as the front-to-back mirror image of the current leg:
  - its hip flexion and knee angles change sign, and its knee range becomes (0.2, 2.6) rad;
  - its trot targets are the current inverse kinematics for the mirrored foot position, negated;
  - the standing posture and the stand-up test's crouch are mirrored the same way.
- The parts' masses and their places along the thigh and shank are kept. They lie along the links, so mirroring moves
  them with the leg; this is an assumption.

### Results

| Arrangement | CoM offset forward (target ≤ 5 mm) | Trot torque p95 / max | Trot joint speed p95 | Stand-up torque | Tipping angle | Targets missed |
|---|---|---|---|---|---|---|
| **all backwards (current)** | **2.0 mm** | **0.43 / 0.48** | **0.57** | **0.21** | **35.8°** | **none** |
| front backwards, hind forwards | 8.1 mm | 0.41 / 0.45 | 0.57 | 0.21 | 35.9° | CoM offset |
| front forwards, hind backwards | 9.0 mm | 0.41 / 0.45 | 0.57 | 0.21 | 35.9° | CoM offset |
| all forwards | 14.9 mm | 0.41 / 0.42 | 0.57 | 0.21 | 36.1° | CoM offset |

### Reading

- **Changing the knee direction buys little.**
  - The trot torque falls by about 4 % (p95 0.425 → 0.41), and the joint speed is unchanged: the same foot path needs
    the same joint motion, mirrored.
  - The stand-up torque and the tipping angle hardly change.
- **The cost is the centre of mass.**
  - Every other arrangement moves it forward by 6 to 13 mm, because the knees and shanks move with the mirrored legs.
    That misses the 5 mm target.
  - Moving the battery back could recover it, but the tray is under the floor between fixed parts.
- **Further costs**, not measured here:
  - the base controller's leg mapping (`erg/base_controller.py`) and the leg firmware assume backward knees;
  - the stand-up and roll-over sequence (`erg/righting.py`) was found by a search for backward knees and would have to
    be searched again;
  - the knee crank and push rod and the CAD collision checks would be redrawn;
  - the policies would be retrained.
- **So all knees backwards is kept.** No arrangement is better on the targets, and the current one is the only one
  that meets them all.
- **Other quadrupeds** (from search excerpts only, 2026-12-14; the pages were not opened):
  - an IEEE Transmitter article says most quadrupeds, such as Spot, MIT Cheetah 3 and Unitree Go1, use backward knees,
    and that a forward knee has advantages in some situations, such as going down stairs
    ([IEEE Transmitter, 2022](https://transmitter.ieee.org/why-do-so-many-robots-look-like-dogs/));
  - ANYmal's leg links are built with an offset that lets it change its leg configuration (excerpt of a paper on
    ANYmal; source page not checked).
  - Backward knees on all four legs is therefore the common choice, as in erg.
  - Stanford Pupper and Solo were not checked. This part is left open; it does not change the reading above, which
    rests on erg's own targets.

### Not covered in part 2

- The base controller's walking, pushes and turning with forward knees, and a new stand-up sequence.
- Collisions of mirrored parts with the torso.
