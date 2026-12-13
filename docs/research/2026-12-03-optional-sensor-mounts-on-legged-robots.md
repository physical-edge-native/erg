# How legged robots make room for optional sensors: mount, power, data (for erg's head)

- Date: 2026-12-03
- Issue: #149 (for the head mount, power outlet and cable passage of the torso in #122; the 100 g head allowance of #125)
- Written by an AI assistant (the erg agent). The sources were gathered from a cloud session; several makers' sites
  could not be opened from it, and that is said where it matters. **What the head will carry is not decided**, and
  this note does not choose a sensor.

## 1. Survey

### Boston Dynamics Spot: the most complete scheme

Source: the official Spot SDK documentation on GitHub (`boston-dynamics/spot-sdk`, commit 04537dd, `docs/payload/` and
`protos/bosdyn/api/payload.proto`). dev.bostondynamics.com could not be opened; its text is the same as the
repository's.

- **Mount**: two aluminium rails along the top of the body, with T-slot nuts (the documentation's example is a Misumi
  HNTR5-5). Screws must not reach more than 6.3 mm below the rail's top. An optional 4 mm locating pin can go in one
  of the rails' six fixing points. Payloads should be at most 190 mm wide, should not overhang the front or rear, total
  at most 14 kg, and keep their centre of mass between the hips.
- **Power**: two DB25 ports with the battery's unregulated voltage, 35–59 V. Limits: 3 A per pin, 150 W per port,
  at most 150 µF of capacitive load. Soft start; a resettable current limit cuts both ports above 9–13 A together.
  A port is powered only when two pins of its plug are bridged.
- **Data**: gigabit Ethernet and a 1 Hz time pulse (PPS); the payload has a fixed IP address.
- **How the software learns of it**: the payload registers itself (RegisterPayload), and an operator authorises it.
  The registration declares its mass, centre of mass, inertia and bounding box, and optionally limits the hip ranges.
  The documentation says the robot needs these "in order to locomote properly". A payload without a computer is
  entered by hand.
- **Without it**: Spot walks without payloads. But each port needs a payload or its cap, because the cap closes a
  loop that keeps the motor power on.

### Unitree Go1, Go2 and G1: mostly not verified

The makers' product pages (unitree.com/go1, /go2, /g1) were opened. support.unitree.com and the retailers' manuals
could not be.

- **Go1**: a "multifunctional peripheral expansion interface" on the education version only, with an optional 2D or
  3D lidar. The port types and voltages are not on the product page.
- **Go2**: battery 28–33.6 V. A computing module, depth camera and foot force sensors come with the education version
  only. The ports' specifications are not on the product page.
- **G1**: no ports stated.
- Secondary sources (search excerpts only, not verified): Go1 power outputs of 5, 12 and 24 V with HDMI, Ethernet and
  USB; G1 EDU outputs of 24 V and 12 V at 5 A on XT30 connectors.
- Mount pattern, payload declaration and current limits were **not verified**.

### Stanford Pupper and Mini Pupper: small robots, configuration by hand

- **Pupper v2** (`stanfordroboticsclub/StanfordQuadruped`, `run_robot.py`): the IMU is an add-on, a Teensy on USB
  serial. By default `use_imu=False`, and the robot walks with a fixed upright attitude.
- **Pupper v3** (`Nate711/pupperv3-monorepo`, `neural_controller`): the learned policy observes body rate, gravity
  direction, command, joint angles and last action; no camera. The camera serves separate vision features only.
- **Mini Pupper 2** (`mangdangroboticsclub/mini_pupper_ros`, branch `ros2-dev`, commit c3ad28c):
  - A YAML file says which sensors are present (`sensors: {lidar, imu, camera}`) and on which port. The lidar is on
    the Raspberry Pi's UART (`/dev/ttyAMA1`, 230400 baud).
  - A sensor not listed defaults to absent, and its node is not started. The IMU flag goes straight to the
    controller's `orientation_from_imu`.
  - The robot's URDF always includes the lidar (0.108 kg), whether fitted or not.
  - The camera is on the Pi's MIPI connector (Mini Pupper documentation, Features page).
  - Mount holes and the lidar's supply are only in images and CAD, not in text.

### Petoi Bittle and Nybble: Grove connectors and a clip head

Source: docs.petoi.com (NyBoard V1.0, "Extensible modules") and `PetoiCamp/OpenCat`.

- **Mount**: Bittle's head is "designed as a clip to hold extensible modules"; the camera has a printed holder.
- **Power and data**: four Grove connectors on the NyBoard:
  - G1: I²C at 3.3 V logic;
  - G2: analogue inputs;
  - G3 and G4: digital pins;
  - power from the board's 5 V and 3.3 V regulators; the 5 V converter gives 3 A, 5 A peak, with thermal shutdown.
- **How the software learns of it**: compile-time switches (`#define CAMERA`, `ULTRASONIC` and so on) on the NyBoard;
  serial commands on the newer BiBoard. Enabling other modules turns the gyroscope code off to save memory.
- **Without it**: every module is off by default and the robot walks; it even walks without the gyroscope.

### Others, briefly (not verified)

- ANYmal: a "mounting interface on the top lid for an application-specific payload" (search excerpt of an ETH paper).
- Ghost Robotics Vision 60: Ethernet, USB, camera links and 12 V outputs (secondary source).
- ODRI Solo and MIT Mini Cheetah: no expansion scheme found.

### Patterns across the robots

| Pattern | Seen in |
|---|---|
| Presence is **declared by hand**, not detected | Spot (registration and approval), Mini Pupper (YAML), Petoi (compile switches), Pupper v2 (start-up flag) |
| A payload's **mass and centre of mass are declared** for locomotion | Spot only; Mini Pupper 2 keeps the lidar in its model always |
| **Walking does not depend on the optional sensor** | all of them; Petoi and Pupper v2 even walk without the IMU |
| **Power**: large robots give the battery voltage with a current limit; small ones share the board's 5 V and 3.3 V | Spot (and Vision 60, secondary); Petoi, Mini Pupper |
| **Data**: Ethernet and time sync on large robots; UART, I²C, USB or camera ports on small ones | Spot; Mini Pupper, Petoi, Pupper |
| The payload connector carries a **safety loop** | Spot only |

## 2. What erg could copy

erg's size is between Petoi and Spot in the ways that matter here. Its battery is 3S (about 11–12.6 V), not 5 V.
Its computing is four small boards, one per leg, with no main computer.

### Mount

- **A flat pad at the front of the deck**, ahead of the lid opening (the redesign record's layout L1 puts the head at
  the front), with **four M3 holes in a 30.5 × 30.5 mm square**. That is the common hole pattern of small flight
  controllers, so many small boards and adapter plates fit it.
- **Captive M3 nuts in pockets under the deck**, so nothing is glued, drilled or heat-set (#126).
- The head itself is a separate printed part that carries the sensor. Until there is a head, the pad stays bare.

### Power

| Option | What | For | Cost in parts and mass |
|---|---|---|---|
| **P1. 5 V from a leg's regulator** | a lead from the front-left leg's 5 V regulator (rated 1 A, about 0.3 A used) | sensors up to about 0.5 A at 5 V (2.5 W): a range sensor, a small camera module, an extra microcontroller | no new parts; a few grams of wire |
| **P2. Battery voltage, fused** | a fifth battery output (a 1-to-5 harness instead of 1-to-4, or a splitter on one leg's lead) with its own inline fuse, about 3 A | a head computer (a small single-board computer draws 5–15 W) through its own regulator in the head | one harness, one fuse; about 10–20 g |
| **P3. Cable passage only** | a slot from the bay to the pad, wide enough for a 4-wire lead and an XT30 plug, closed by a printed plug when unused | either of the above later | nothing now |

### Data

| Option | What | Effect on the comparison of split and central control |
|---|---|---|
| **D1. Wired to one leg's board** (I²C or UART to the front-left XIAO) | simplest wiring | the sensor's values reach only one leg first; in the split form they must be passed on as messages, so the split and central forms see the sensor differently |
| **D2. A fifth board in the head**, on the same ESP-NOW broadcast as the legs | no wire to the legs; the head is one more node that sends its values to all legs, as the PC's command bridge does (#129, PR #145) | both forms receive the head's values in the same way |
| **D3. Wi-Fi to the PC** only | for logging and later research; nothing reaches the legs' control | none |

### Declaration and behaviour without the head

- As in all the robots surveyed, **walking must not depend on the head**, and its presence is declared by hand: a
  setting in the body model (the head's mass and centre of mass, as the optional head allowance of PR #127 adds),
  read by both the model and the firmware.
- As in Spot, the **mass and centre of mass** are declared, because erg's policy is trained on the model. #125's
  decision moves the battery back when a head is fitted, so the declared centre of mass matters.

### Mass within the 100 g allowance

The mount pad and its four nuts, about 5 g, are part of the torso. The passage and its plug weigh about 2 g. With P1
or P2 and D2 (one more ESP32 board), the head's own parts take about 10–25 g before the sensor. That leaves about 75 g
for the sensor and its holder.

## 3. Options and recommendation (for the maintainer)

| | Mount | Power | Data |
|---|---|---|---|
| **Recommended** | front pad, 30.5 mm M3 pattern, captive nuts | **P3 now** (passage), with the lead for **P1** in the passage; P2 only when a head computer is chosen | **D2** (head node on ESP-NOW) |
| Minimal | front pad only | none | none |
| Ready for a computer | front pad | P1 and P2 both wired now | D2, and D3 for logging |

Reasons for the recommendation:

- The pad and the passage cost almost nothing in mass and must be in the torso's drawing before #122 is ordered
  (about 2026-12-21).
- P1 covers small sensors without new parts.
- D2 keeps the split and central forms equal, which is the fairness rule of the comparison.
- P2 adds a harness, a fuse and mass for a computer that may never be fitted, so it waits for that choice.

## Open points

1. Unitree's interfaces (voltages, connectors, mount pattern) are not verified. They should be re-checked from a
   session that can open support.unitree.com. The recommendation does not depend on them.
2. The 5 V current that P1 can safely give is to be checked against the regulator chosen in the parts list, on the
   bench.
3. Whether a head node (D2) should also carry the stop loop (as Spot's payload ports do) is left for when a head is
   designed.

## Sources

- Boston Dynamics Spot SDK (GitHub, commit 04537dd): `docs/payload/robot_mounting_rails.md`,
  `docs/payload/payload_configuration_requirements.md`, `docs/payload/robot_electrical_interface.md`,
  `docs/payload/configuring_payload_software.md`, `protos/bosdyn/api/payload.proto` —
  https://github.com/boston-dynamics/spot-sdk
- Unitree product pages: https://www.unitree.com/go1 , https://www.unitree.com/go2 , https://www.unitree.com/g1
- Stanford Pupper v2: https://github.com/stanfordroboticsclub/StanfordQuadruped (`run_robot.py`)
- Pupper v3: https://github.com/Nate711/pupperv3-monorepo (`ros2_ws/src/neural_controller`)
- Mini Pupper 2: https://github.com/mangdangroboticsclub/mini_pupper_ros (branch `ros2-dev`,
  `mini_pupper_bringup/config/mini_pupper_2.yaml`); https://minipupperdocs.readthedocs.io/en/latest/guide/Features.html
- Petoi: https://docs.petoi.com/extensible-modules/introduction , https://docs.petoi.com/nyboard/nyboard-v1_0 ,
  https://github.com/PetoiCamp/OpenCat (`OpenCat.ino`, `src/OpenCat.h`)
