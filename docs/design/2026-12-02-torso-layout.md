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

## Still to check

- The Waveshare adapter's outline with its screw terminal (taken as 28 × 42 × 12 mm; *guess*), the stop button's
  head (30 mm across, 20 mm high; *guess*), and the snap clips' and latch's fit. They are checked on the parts bought
  and on the test print.
- **Step 3**: redraw the printed torso in `erg/cad_l1.py` and `erg/cad_leg.py` from this layout (closed floor, lid,
  tray, shelves), update the model's torso mass with the drawn parts, and run the righting sequence in MuJoCo with
  the tray under the body (the robot lies on it when on its back).
- The parts the layout adds go into the shopping list for the maintainer: the stop button and switch (#129), XT60
  fuse holder and split harness, and DC cables (#126).
