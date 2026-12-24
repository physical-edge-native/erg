# Developable quadrupeds of erg's size, from original sources

- Date: 2026-12-03 (every value was checked on this date; Petoi's and MangDang's pages re-checked on 2026-12-07, and
  erg's own values updated to main on 2026-12-07)
- Issue: #138
- Decision behind it: pena-meta `decisions/2026-12-02-evaluation-repositories-and-erg-comparison.md` (item 4): erg's
  reference for cost and capability is a developable quadruped of the same size.
- Written by an AI assistant (the erg agent). The sources were gathered with web search and fetches from a cloud
  session.

## How the values were checked

- **primary**: read on the maker's or authors' own page, paper or repository.
- **snippet**: the maker's page was found by search, but the page could not be opened from the session (its host
  was not reachable), so only the search result's excerpt was read. To be re-checked by opening the page.
- **secondary**: only a retailer or a news article gave the value.
- **not found**: no source was found.

Hosts that could not be opened on 2026-12-03: petoi.com, docs.petoi.com, mangdang.net,
mangdangroboticsclub.github.io and pupper-v3-documentation.readthedocs.io.

Re-check on 2026-12-07:
- www.petoi.com and docs.petoi.com opened, and the Bittle X V2 values below are now primary.
- petoi.com without "www" still did not resolve. Its technical-specifications address now redirects to the page for
  Bittle X V2 with the optional arm (see open point 1).
- www.mangdang.net answered "not found" for its home page and for the Mini Pupper 2 page.
- minipupperdocs.readthedocs.io opened, but it gives Mini Pupper 2's specifications only as images, so those values
  stay secondary.
- pupper-v3-documentation.readthedocs.io was not tried again, and its values stay snippets.

erg's own values are from its MuJoCo model and design records. erg has **not been built yet**, so none of its
values is measured on hardware. erg's parts cost is not written here.

## Comparison

| | erg body L1 (design) | Petoi Bittle X V2 | Mini Pupper 2 | MiNI-Q |
|---|---|---|---|---|
| Mass | 1.320 kg in the model (target ≤ 1.33 kg without a head, #136) | 265–290 g, the range given for the compared models [14] | 450 g (secondary [5]) | 240 g [8]; 270 g in the later paper [9] |
| Size | torso 130 × 102 × 33 mm, without the legs (CAD outline) | 200 × 110 × 110 mm [14] | 210 × 110 × 140 mm (CM4) or 165 mm high (Pi 4) (secondary [5]) | 138 × 92 × 57 mm [8] |
| Actuated joints | 12 (3 per leg) | 8 leg joints (2 per leg) + 1 head, for the Bittle family [3] | 12 (3 per leg) [5][6] | 8 (2 per leg; no side-to-side hip joint) [8][9] |
| Actuators and feedback the user can read | ST3215 serial-bus servos: position, speed, load, voltage, temperature | P1S (alloy) or P1L (plastic) servos; Bittle X V2's servos are "with feedback" [14]. Position is read back over the PWM signal wire, for servos made after March 2024, on ESP32 BiBoards only [21] | SCS0009 serial-bus servos: position, speed and load can be read; current, voltage and temperature return 0 [6] | DYNAMIXEL XL330-M077-T on a TTL bus; joint states read over the bus; BNO055 IMU [9] |
| On-board computer | one XIAO ESP32-S3 per leg (four boards) | BiBoard, dual-core ESP32 at 240 MHz [4] | Raspberry Pi (CM4 or Pi 4) and an ESP32-S3 for the servos [7] | ESP32-S3 runs the policy, ESP32-C3 runs the servo bus and IMU [9] |
| Low-level joint control for the user | position goals with speed and torque limits over the servo bus; the servos' gains are set by registers | angle commands; gains not documented in the sources read [4] | position and speed goals, torque on or off; no gains or torque commands [6] | position goals; the servo's own PD (P = D = 400); no torque command [9] |
| Self-trained policy on board | planned: trained on a CPU, run on each leg's board through Dyne's `mlp-actor`; not yet on hardware | not found; the README mentions learning research but names no on-board policy [4] | none from the maker; the official learning page is a placeholder [10] | **yes**: MLP 86 → 128 → 128, under 100k parameters, about 594 µs per step on the ESP32-S3 [9] |
| Simulator models | MJCF and URDF, generated from `erg/design.py` (`models/`) | an official "Bittle X Simulator" page, linked from [14] but not opened; a community URDF [11] | URDF in `mini_pupper_ros` (branch `ros2-dev`); no MJCF found [12] | Isaac Gym, MuJoCo and Isaac Lab used [9]; model files not found |
| Licence and source | MIT or Apache-2.0, all in this repository | firmware MIT [4]; hardware not found | software Apache-2.0 (one GPL module) [6][12]; hardware not found | MIT repository, but only README and media so far [13] |
| Maker's list price | not written here | Bittle X V2: listed on the maker's site [14] (amount removed, #189) | not found on a maker page; a basic kit at the 2022 Kickstarter launch (secondary [5]; amount removed, #189) | not found |

For context only, larger or research robots:

| | Stanford Pupper v3 | ODRI Solo-12 |
|---|---|---|
| Mass and size | not found (documentation host not reachable) | about 2.5 kg; 45 × 30 × 6 cm [16] |
| Actuators | 10:1 planetary gearbox, about 3.5 N·m peak (snippet [15]) | brushless motor with 9:1 belt drive, 2.5 N·m at 12 A, optical encoder; torque-controlled [17] |
| Computer | Raspberry Pi 5 [18] | tethered in the hardware description [16]; a 2023 paper runs its policy on a Raspberry Pi 4 on the robot [19] |
| Learned policy on board | yes, `neural_controller` [18] | yes [19] |
| Models and licence | URDF and MuJoCo XML; GPL-3.0 [18] | PyBullet description; BSD-3-Clause [20] |

## What differs in erg, as far as the sources show

- **One microcontroller per leg.** None of the robots above has a separate board for each leg. MiNI-Q comes closest
  in its kind of computer: it runs a learned policy on an ESP32-S3, but one board runs the whole body [9]. A board for
  each leg is what lets erg run split control and central control on the same body (`docs/design/2026-11-24-scope.md`).
- **Three joints per leg on a microcontroller.** Mini Pupper 2 also has 12 joints, but its computer is a Raspberry
  Pi; Bittle and MiNI-Q have two joints per leg.
- **Heavier.** erg's model is about 2.9 to 5.5 times the mass of the three robots of its kind (2.9 against Mini
  Pupper 2's 450 g; 5.0 against Bittle's 265 g; 5.5 against MiNI-Q's 240 g, 4.9 against its later 270 g), mostly from
  larger servos (ST3215).
- **Less finished.** The others are built and sold or demonstrated; erg is a design that has not been printed.
- **Not yet shown:** a bit-for-bit check of the policy between the PC and the microcontroller. It is planned
  through Dyne, and can be stated only after it is measured on the boards (dyne#156).
- **Already shown elsewhere:** a learned walking policy on an ESP32-S3 (MiNI-Q [9]). erg's novelty is not running a
  policy on such a chip, but splitting it across the legs and comparing with the central form.

## Open points and conflicts

1. Bittle X V2's technical-specifications address now redirects to the page for the version with the optional arm.
   That page gives 190 × 153 × 107 mm and 269–353 g, without saying which figures include the arm. The table uses the
   comparison page [14]. Pupper v3's snippet values are not re-checked.
2. MiNI-Q's mass differs between the two papers (240 g and 270 g); neither explains it.
3. MiNI-Q's design files are said to be released, but the repository has none yet.
4. Solo-12: the hardware description is tethered, while a paper runs on an on-board Raspberry Pi 4.
5. Mini Pupper 2's official specification page gives the values as images only; secondary sources disagree on its
   height (140, 160 or 165 mm).
6. Mini Pupper 2 Pro: no current official source found; left out.

## Sources

1. https://petoi.com/pages/robot-dog-bittle-x-technical-specifications (not used since 2026-12-07; it redirects to
   https://www.petoi.com/pages/bittle-x-robot-dog-with-arm-specifications)
2. https://eu.robotshop.com/products/petoi-bittle-x-v2-pre-assembled-w-alloy-servos (retailer)
3. https://github.com/PetoiCamp/OpenCat
4. https://github.com/PetoiCamp/OpenCatEsp32-Quadruped-Robot
5. https://www.cnx-software.com/2022/10/19/mini-pupper-2-raspberry-pi-4-cm4-robot-dog-esp32-ros2-servo-feedback/ (news)
6. https://github.com/mangdangroboticsclub/mini_pupper_2_bsp (`esp32/main/mini_pupper_servos.h`)
7. https://github.com/mangdangroboticsclub/mini_pupper_2_bsp (README and `esp32/README`)
8. Koh et al., MiNI-Q hardware paper, arXiv:2603.11537v2, https://arxiv.org/html/2603.11537v2
9. Flores Alvarez et al., "Around the World", arXiv:2610.02728v1, https://arxiv.org/html/2610.02728v1
10. https://github.com/mangdangroboticsclub/MiniPupperDocs (`docs/guide/ReinforcementLearning.rst`); the same placeholder
    at https://minipupperdocs.readthedocs.io/en/latest/guide/ReinforcementLearning.html (opened 2026-12-07)
11. https://github.com/AIWintermuteAI/Bittle_URDF (community)
12. https://github.com/mangdangroboticsclub/mini_pupper_ros/tree/ros2-dev/mini_pupper_description/urdf
13. https://github.com/RoMeLaUCLA/miniq-public
14. https://www.petoi.com/pages/bittle-robot-dog-model-overview (opened 2026-12-07: "Bittle X V2 vs Bittle")
15. https://pupper-v3-documentation.readthedocs.io/en/latest/learn_more/tech_specs.html (snippet)
16. https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/blob/master/mechanics/quadruped_robot_12dof_v1/README.md
17. https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/blob/master/mechanics/actuator_module_v1/README.md
18. https://github.com/Nate711/pupperv3-monorepo
19. arXiv:2309.16683, https://arxiv.org/html/2309.16683
20. https://github.com/open-dynamic-robot-initiative/robot_properties_solo
21. https://docs.petoi.com/apis/serial-protocol/feedback-servos.md (opened 2026-12-07)
