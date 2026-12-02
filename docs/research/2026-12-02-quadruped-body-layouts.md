# How small and mid-size quadrupeds build their body: shell, battery, electronics, stop button

Date: 2026-12-02. Issue: #136 (step 1). Written by an AI assistant from web search results; each point names its
source, and what could not be checked is said plainly. It changes no design by itself; the layout record of #136
uses it.

## Why this note

The torso of body L1 (`erg/cad_l1.py`) has a 60 × 86 mm window in both the floor and the deck, so the body is open
from top to bottom. The maintainer asked why, and how other quadrupeds hold the battery, the electronics and the
stop button.

**Why the windows are there (from erg's history).** They appeared with the first layout CAD of body L1 (commit
03dcdeb, Issue #59), whose printed masses feed the MuJoCo model. No reason was written down. Their effect is
measurable: the two windows remove **25.7 g** of PLA (20.9 g in MJF nylon), and with them the layout torso weighs
87.06 g, exactly the design's budget of 87 g (`erg/design.py`, `PLA_TORSO`). So they were most likely a lightening
cut to meet the mass budget, not a functional opening. *This is an inference from the numbers, not a recorded
decision.*

## What others do

| Robot | Body | Battery | Electronics | Stop / power |
|---|---|---|---|---|
| **Unitree Go2** (commercial, about 15 kg) | closed shell | a pack that slides in **from the side** and clicks in; removed by pressing two snaps; charged off the robot (owner's manual, via [ManualsLib](https://www.manualslib.com/manual/3774520/Unitree-Go2.html)); iFixit: "removable from the side of the dog by hand", the body opens with a few screws ([iFixit](https://www.ifixit.com/News/109048/unitree-go2-is-an-impressively-affordable-robot-dog-but-is-it-repairable)) | inside the shell | not checked |
| **Boston Dynamics Spot** (commercial, about 30 kg) | closed shell | removed from the **belly** with the robot on its back ([UW robot learning protocol](https://uwrobotlearning.github.io/Protocols/spot.html)) | inside | a physical **e-stop on the back** added later, in addition to the tablet's stop; it cuts motor power ([Boston Dynamics](https://bostondynamics.com/?p=5926), [DroneDeploy docs](https://docs-automate.dronedeploy.com/robotics-toolkit/agent-plugins/spot/e-stop)) |
| **Stanford Pupper v3** (open source, small) | frame with a "backpack" | not checked | on a power distribution board ([tech specs](https://pupper-v3-documentation.readthedocs.io/en/latest/_sources/learn_more/tech_specs.rst.txt)) | an **E-STOP switch on the backpack, on the back**, that cuts power ([safety page](https://pupper-v3-documentation.readthedocs.io/en/latest/using_pupper/safety.html)); the earlier version had a power switch on the top panel ([CS123 lab](https://cs123-stanford.readthedocs.io/en/latest/schedule/labs/fall-23/lab-4.html)) |
| **Mini Pupper 2** (commercial kit, small) | closed body; body parts moulded since v2 ([assembly guide](https://minipupperdocs.readthedocs.io/en/latest/guide/Assembly/MiniPupper2.html)) | **slides backwards into the body and is secured**; charged by USB on or off the body | inside | a power switch (no plugging of wires) ([assembly guide](https://minipupperdocs.readthedocs.io/en/latest/guide/Assembly/MiniPupper2.html)) |
| **Petoi Bittle** (commercial kit, about 300 g) | open frame | slides into a **latched track under the body**, no screws; slid along the track to tune the centre of mass ([Petoi docs](https://docs.petoi.com/technical-support/battery), [Bittle X+arm guide](https://guide.petoi.com/product/bittle-x+arm/quick-start-guide/unboxing)) | on the body's top | the battery's own button (not checked in detail) |
| **ODRI Solo-12** (open source, research) | open frame | the released robot runs on an external supply and Ethernet; an onboard battery (two packs, front and back) with e-stop handling is only a community proposal ([fork's README](https://github.com/UjvalMadhu/open_robot_actuator_hardware/blob/master/mechanics/quadruped_robot_12dof_v1.1/README.md)) | master board | e-stop in that proposal |

**Could not be checked:** battery bay dimensions and latch geometry (no drawings in the sources; the CAD files of
Mini Pupper and Pupper would have them); Go2's stop button; Bittle's power switch; how any of them route the leg
cables. Prices are left out on purpose.

## What this suggests for erg (inputs to the layout record, not decisions)

1. **A closed body is the norm** once a battery and boards are inside. Open frames (Bittle, Solo) are either very
   small or tethered. The deck needs a lid anyway, so the window saves mass but not a part.
2. **Battery: slide in, latch, charge off the robot.** Three of the four with an onboard pack slide it into a track
   or bay: Go2 from the side, Mini Pupper backwards into the body, Bittle under the belly. All need no tools, and
   the pack is charged off the robot or through a port. Spot's belly hatch suits a robot that lies down to be
   serviced. For erg, a bay open at the **rear or side**, with a printed latch, fits the "no tools" rule of #136.
   The battery's lead and connector should stay reachable from outside.
3. **Stop button on the back**, reachable while the robot walks: Spot and Pupper v3 both put it there. For erg it
   must also stay out of the thighs' path in the righting sequence (#136). That rules out the deck's edges near
   the hips and leaves the middle of the deck.
4. **Mass.** Closing both windows costs about 21 g in MJF nylon. With the heavier push rod of #126, the body is
   already over its 1.2 kg target in PLA and back under it in MJF (PR #141). The torso's design therefore depends
   on the decision asked in #126.
