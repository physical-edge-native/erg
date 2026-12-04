# Torso of body L1: closed body, lid, battery tray, electronics, stop button

Date: 2026-12-02 (Japan time). Issue: #136 (step 2, the layout; the printed torso is redrawn from it in step 3).
Research behind it: `docs/research/2026-12-02-quadruped-body-layouts.md` (PR #142). Printed parts are counted at
MJF PA12's density (the maintainer's decision of 2026-12-02, #126). The layout is in `erg/torso_layout.py` and is
checked by `tests/test_torso_layout.py`. This record was written by an AI assistant.

![layout](images/2026-12-02-torso-layout.png)

## The space

The torso is 130 × 102 mm outside, with 25.5 mm between the floor and the deck (`erg/cad_l1.py`). The four
abduction servos fill both ends (|x| ≥ 29.2 mm, from y 4.9 to 50.1 mm on each side). That leaves a **central bay of
58 × 98 × 25.5 mm**, plus a 9.8 mm corridor along the middle between each end's two servos.

## Decisions in this layout (proposed; small ones within #136, made here)

1. **Closed body, deck as a lid.** The floor and the deck have no windows. The windows were a lightening cut to meet
   the 87 g budget in PLA (research note); closing them costs 21 g in MJF. The deck's middle part is a **lid held by
   printed snap clips**, removed by hand, over the central bay. Nothing is fixed to the lid except the stop button and
   the switch, whose short leads have enough slack to lift it.
2. **Battery tray under the floor**, where the model's battery already hangs (`erg/design.py`, 12.5 mm below the
   torso's centre). The battery slides in from the robot's **left side** without tools. A printed snap latch at the
   mouth holds it. Its lead comes out at the mouth and plugs into the body's XT60 lead. It is charged off the robot,
   as on Go2, Mini Pupper and Bittle (research note). The tray's inside is 36 × 92 × 26 mm.
3. **Electronics inside the central bay, one leg per quarter.** Each leg's servo bus adapter lies on the floor in
   its quarter, under a printed shelf. The leg's XIAO ESP32-S3, its IMU and its 5 V regulator sit on the shelf (see
   the figure). Each quarter is 28 × 42 mm. The quarters are 2 mm apart in x and 8 mm apart in y, so the middle
   corridor carries the power and the leads.
4. **Stop button and power switch on the lid**, in the rear half of the middle: a latching 22 mm panel-mount
   mushroom button (option (c) of #129) and the switch beside it. Both are reachable from above while the robot
   walks.
5. **Out of the righting path.** Over the lid, a region of **110 × 98 mm and up to 20 mm high** is never reached by a
   leg part at any pose the stand-up sequence reaches in MuJoCo, nor at the walking poses. At 130 mm long a thigh
   reaches it. The button and the switch stay inside this region (tested).
6. **Head mount (#125)** stays at the front face, outside the lid, unchanged by this layout.

## Battery sizes that fit (for buying the battery and charger)

| | Accepted |
|---|---|
| width (across the tray, x) | up to **34 mm** |
| length (into the tray, y) | **60 to 90 mm** (below 86 mm, a printed spacer at the closed end) |
| thickness | up to **24 mm** |
| cells and voltage | **3S** (11.1 V nominal, 12.6 V full), as the 12 V servos need |
| mass | up to about 130 g (the model counts 120 g) |
| lead and connector | the pack's own lead at the mouth end, with an **XT60** (or the pack's connector plus a ready-made adapter to XT60) |

- **Fits:** the pack in the parts list, G-FORCE Noir 3S 1300 mAh (86 × 30 × 17 mm, 99 g), with 2 mm to spare in
  width, 4 mm in length and 7 mm in thickness.
- **Does not fit:** the common "standard" 3S 1300 mAh shape of about 73 × 35 × 25 mm, which is too wide and too
  thick. Long, thin packs of 850 to 1300 mAh (about 30 × 70–90 × 15–22 mm) fit.
- The charger must balance-charge 2S/3S LiPo and match the pack's balance plug. The G-FORCE G3 DUO in the parts list
  does.

## Power and cable routes (no soldering, drilling, gluing or stripping, #112 and #126)

- **Power**: battery → XT60 at the tray's mouth → XT60 inline fuse → power switch (on the lid) → a ready-made XT60
  1-to-4 split harness → one ready-made XT60-to-5.5 × 2.1 mm DC cable into each leg's servo bus adapter (its DC
  jack, #126). The harness and its leads run in the middle corridor.
- **5 V**: each leg's regulator takes its input from its adapter's supply and feeds its XIAO.
- **Servo cables**:
  - the abduction servo plugs into its leg's adapter directly, from the same quarter;
  - the hip and knee servos' cables enter through the opening in the side wall around the abduction servo's near
    end (`torso_cradle_fl`, PR #72's design), along the leg, held by cable ties at the thigh's tie slots.
- **Foot switch leads** follow the same path to the leg's XIAO. **WAGO** lever connectors (where any join remains,
  for the foot switch's ground) sit in the corridor.
- **Stop loop**: the button's normally closed contact is a loop through all four boards' input pins (option (c)).
  How the 12 V is cut after the delay is #129's parts question.
- **Heat**: the regulators carry at most about 0.3 A each (one XIAO and one IMU), well under their 1 A rating, so
  no vents are planned. To be confirmed by touch on the bench.

## Mass and centre of mass (MJF, in the model)

| | mass | height ÷ half width (≤ 1.5) | tipping angle (≥ 34°) | all ten targets |
|---|---|---|---|---|
| now (windows, electronics on the deck) | 1.162 kg | 1.419 | 35.17° | met |
| closed body and tray (+30 g), electronics on the deck | 1.192 kg | 1.419 | 35.17° | met |
| **closed body and tray, electronics inside (this layout)** | **1.192 kg** | **1.404** | **35.46°** | **met** |

Moving the electronics from the deck into the bay lowers the centre of mass, which raises the tipping angle. The
battery's 120 g in the model is an estimate; the G-FORCE pack is 99 g.

## Step 3: the torso redrawn (2026-12-02)

![closed torso](images/2026-12-02-torso-closed.png)

`erg/cad_l1.py` draws the layout as the printed torso:
- closed floor and deck;
- a 54 × 94 mm lid in the deck's opening, with holes for a 22 mm button and a 12 mm switch (the switch's hole is a
  placeholder until #129 chooses it);
- four 1.2 mm shelves on posts;
- the battery tray (1.5 mm walls, a windowed bottom, open on the left).

The snap clips and the latch come with the detailed design. Decisions made here to keep the mass within the target:

- **Panels 1.5 mm** (floor, deck, side walls, lid; was 2 mm in PLA). The abduction servos' caps, which carry the
  load, are unchanged. The test print checks stiffness.
- **The tray's bottom has a window** with 6 mm rims, and the battery rests on them.
- **Torso 94.4 g in MJF**, which `erg/design.py` now uses. A fully walled tray and 2 mm panels would have been 118 g.

**The model** (`erg/design.py`, `models/quadruped.xml`):
- the battery sits in the tray (lower than before);
- the electronics sit in the bay;
- the tray is a collision box under the torso.

With all of it the body is **1.186 kg**, all ten targets are met, and the centre of mass is lower: height ÷ half
width 1.389 (was 1.419), tipping angle 35.74°.

**Ground clearance of the tray** (*worked out* in MuJoCo):
- standing, its bottom is 116 mm above the floor; at the 0.2 m/s trot, at least 106 mm;
- in the stand-up sequence the robot rolls over the tray. Without the tray in the collision model its corners went
  up to 23 mm "into" the floor, so the robot does touch it. **With the tray as a collision box, the stand-up sequence
  still succeeds** from the back, either side and standing, both push sides, three seeds each, joint torque within
  0.9 of stall (`tests/test_righting.py`, all passing).
- The tray is therefore a contact surface when the robot falls or rolls. Its outer edges should be rounded in the
  detailed design, and its walls checked on the test print.

## Head mount, passage and lead (2026-12-03, Issue #149)

The maintainer chose the recommended option of #149 on 2026-12-03 (research note: PR #150). Drawn here as part of
#122; what the head carries is not decided. Written by an AI assistant (the erg agent).

- **Pad**: a block on the deck, 36 × 36 mm and 4.5 mm high, centred 40 mm ahead of the torso's centre
  (`erg/torso_layout.py` `head_pad`, `erg/cad_l1.py` `head_pad`). It has four M3 holes in a 30.5 mm square, each
  with a side pocket that takes an M3 nut, open towards the nearer side. The nuts cannot go under the deck, which is
  only 0.4 mm above the abduction servos.
- **Lid opening moved back 6 mm** (its centre at x = −6 mm). In the righting sequence the thighs sweep over the deck's
  front corners ahead of x = 60 mm (checked in MuJoCo poses: a pad reaching x = 64 mm was hit). The pad now ends at
  x = 58 mm and starts 1 mm ahead of the lid opening. The stop button and the power switch stay on the lid, as before.
- **Passage**: a 12 × 8 mm slot through the deck and the pad, over the corridor between the front abduction servos,
  so that the lead comes up under the head. Closed by a printed plug while there is no head.
- **Lead**: 5 V for **2 A** to the head from the USB-C port of the shared 5 V converter, through a ready-made USB-C
  power lead in the passage (no stripping, #126).
- **The 5 V supply** (maintainer's decision on #126, 2026-12-03, replacing the per-leg UBECs of the first shopping
  list, whose input leads would have needed stripping): **one iFlight PD100W** converter with an XT60 input on a Y
  branch of the harness. Its USB-A port feeds the four leg boards through a 1-to-4 USB power lead, and its USB-C port
  feeds the head. The sellers give 5 V at 4.8 A over both ports; the legs take about 1.6 A at radio peaks
  (*estimate*), so the head's 2 A fits.
  - It sits **under the floor behind the battery tray** (`erg/torso_layout.py` `converter`: 72 × 27.5 × 20 mm, centre
    at x = −19 mm), in a printed holder drawn with the torso's detail, no lower than the tray.
  - Its 58 g (48 g listed, plus about 10 g of USB leads) is in the model (`CONVERTER_5V`). With it the body is
    **1.248 kg**, 2 g under the 1.25 kg target without a head, and every body target is met (tipping angle 35.9°,
    centre of mass 2 mm ahead of the support centre). The margin is small: the battery's and the electronics' real
    masses decide it.
  - `hardware/bom.csv` is brought in line after #118 (daytime work) merges.
- **Room in the head**: the pad and passage serve a head with **up to three small boards** (XIAO size,
  21 × 17.5 mm, about 3 g each) for perception split across boards, all on the one 5 V lead, within the 100 g
  allowance. The head part itself is drawn when its content is chosen.
- **Data**: the head's boards join the legs' ESP-NOW broadcast (#129, PR #145, for the message). Every message
  names its sender, so any number of perception nodes, in the head or as devices in the space, feed the legs in the
  same way, and the policy does not depend on where perception runs. The
  head's values would enter the policy as extra observations. Dyne's `.dynm` models are limited to 8,192 parameters,
  and the actors are now 5,910 per leg and 7,176 central (48 × 48), so the central form has room for about 20 more
  inputs at that size (each input adds 48 parameters). Nothing is retrained now.
- **Mass**: the pad adds 4.3 g to the torso (`PLA_TORSO` 0.0947 → 0.0990 kg, after the lid's rim of #155); the body is 1.190 kg in the model,
  within the target of 1.25 kg without a head (#126; 1.35 kg with the 100 g head allowance).
- **The test leg's torso corner** (`torso_cradle_fl`, in the order package) is cut from this torso. It now includes
  the deck between x = 25 and 27 mm, where the lid opening was before, and the pad's corner. The servo's cradle that it
  tests is unchanged, so the part is ordered as exported before this change (coordinator, #149).

## Stop button lowered (2026-12-04, #129 option (a′))

- **Hind shelves:** they hold only the XIAO and the IMU now that the shared 5 V converter has replaced the regulators,
  and they span |y| = 12 to 49.5 mm.
- **Collar:** the stop button (IDEC XA, 23.9 mm deep) stands on a 12 mm printed collar on the lid, at x = −15 mm,
  y = 0. Its body ends 1.1 mm above the hind adapters, and its head is about 32 mm above the lid.
- **Checks:** a test checks the body against every electronics box, and the button's column against the legs in every
  stand-up pose.
- **Mass:** the collar adds about 4 g to the torso (`PLA_TORSO` 0.1029 kg); the body is 1.316 kg (target 1.32 kg,
  #129).

This section was written by an AI assistant (the erg agent).

## Still to check

- The Waveshare adapter's outline with its screw terminal (taken as 28 × 42 × 12 mm; *guess*), the stop button's
  head (30 mm across, 20 mm high; *guess*), and the snap clips' and latch's fit. They are checked on the parts bought
  and on the test print.
- The detailed design of the torso (snap clips, the battery latch, rounded tray edges, the cable openings) in
  `erg/cad_leg.py`, from the layout CAD above.
- The parts the layout adds go into the shopping list for the maintainer: the stop button and switch (#129), XT60
  fuse holder and split harness, and DC cables (#126).
