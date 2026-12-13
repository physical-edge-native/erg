# Stop button on the body and the operator's command path (body L1)

- Date: 2026-12-03
- Issue: #129 (decisions of 2026-11-30: option (c) for the button; a phone page and the PC keyboard for the operator)
- Related: #128 (the leg firmware's safety states; design record in PR #133), #136 (closed torso, merged in #144),
  #112 and #126 (no soldering, no stripping of power wire)
- Status: proposal for review. This record was written by an AI assistant (the erg agent) and has not been checked
  on hardware. Part numbers are candidates to be checked on the part bought; prices are not written here.

## What was decided, and what this record adds

The maintainer chose (2026-11-30):

1. **Button, option (c):** pressing the button on the body opens a loop read by all four leg boards, which damp at
   once (#128); the 12 V servo power is cut after a short delay or on a second action.
2. **Operator:** a web page on a phone (no app) served by the PC, and the same commands from the PC keyboard. Both
   send a regular "alive" message; when it stops, the robot damps.

This record proposes the parts and wiring for (1), and the path of commands for (2).

## 1. The button and its two circuits

### The button (chosen 2026-12-04, level 1: IDEC XA, 29 mm head)

The maintainer found the 40 mm button of the first draft too large for a 102 mm wide body. A check of the candidates
(makers' catalogs as quoted by distributors; the makers' own pages could not be opened from the cloud session, so
values marked *to check* are taken from those quotes):

| Button | Panel hole | Head | Depth behind the panel | Mass | Contacts, terminals |
|---|---|---|---|---|---|
| IDEC XW1E-BV402M-R (first draft) | 22.3 mm | 40 mm | about 46 mm | 72 g | 2 NC, screw |
| IDEC XN1E-BV402MR | 30.5 mm | 40 mm | about 48 mm | about 63 g | 2 NC, screw |
| Omron A22E/A22NE-S (30 mm head) | 22 mm | 30 mm | *to check*, typically 40 mm or more | about 67 g | 2 NC, screw or push-in |
| **IDEC XA1E-BV3U02T-R (chosen)** | **16.2 mm** | **29 mm** | **23.9 mm** | **about 14 g** | **2 NC, 2.8 mm quick-connect tabs** |

- **Chosen: IDEC XA1E-BV3U02T-R.** It is the smallest latching, twist-release stop with two normally closed contacts
  and terminals that need no soldering (insulated 2.8 mm receptacles). It is about one fifth of the first draft's
  mass.
- **What is lost with the smaller head:** a 29 mm head is harder to hit with the palm than a 40 mm one, especially
  while the robot moves. ISO 13850 asks for an actuator the palm can press easily, red on a yellow background where
  possible; no minimum diameter was found. A yellow printed ring around it makes it easier to see.
- **Depth:** even 23.9 mm does not fit flat on the lid. The lid's underside is 25.5 mm above the floor, and the
  shelves with the boards under the button's place reach to about 3 mm under the lid. The button therefore sits on
  a **printed collar about 22 mm high**, so that its body ends above the boards. Its head then stands about 42 mm
  above the lid. Two checks in MuJoCo:
  - the region over the button's place (x −30 to 0 mm, y ±15 mm) is clear of every leg part at every pose of the
    stand-up sequence, up to 50 mm above the lid;
  - with a 29 × 29 mm box 20, 32 or 42 mm high on the lid there, the robot stood up in 18 of 18 runs from its back
    and both sides (worst torque 0.55–0.57 of stall).
- **To check on the part bought:** the height above the panel, the panel thickness range (the collar's top is 2 mm),
  and the contacts' minimum switching load for the 3.3 V loop.
- The lid's hole changes from 22.5 to 16.5 mm (`ESTOP_HOLE`), drawn with the collar in the torso's detail (#122);
  16.3 mm since 2026-12-05 (#173), because MJF prints holes close to the drawing and 16.5 mm left the button 0.3 mm loose.
- **Lowered (2026-12-04, option (a′) on #129):**
  - With the shared 5 V converter, the per-leg regulators are gone, so the hind legs' shelves now start at
    |y| = 12 mm and leave the button's body room down to just above the servo bus adapters.
  - The collar is **12 mm** high (32 mm across, 2 mm top as the panel) instead of about 22 mm.
  - The head's top is about **32 mm** above the lid instead of about 42 mm.
  - The body ends 1.1 mm above the adapters (`erg/torso_layout.py` `estop_body`, tested).
  - The stand-up sequence succeeded 18 of 18 times with a 32 mm block at the button's place.

### Circuit A: the stop loop to the four leg boards (contact 1)

- A signal loop at 3.3 V logic level, not power: a ground wire from one board runs through **contact 1** and then
  daisy-chains to one input pin on each of the four boards (each pin with the internal pull-up enabled).
- Closed loop: every pin reads low. Button pressed (or a wire pulled out): every pin reads high, and each board damps
  on its own after two reads in a row (40 ms, #128).
- All four boards share ground through the 12 V supply's negative, so one ground return is enough.
- Wiring: the boards' pins are on 2.54 mm headers; jumper wires with Dupont ends go to a WAGO 221 lever connector,
  and a short lead with a ferrule or a pre-crimped fork goes to the button's screw terminal. Signal wire only, so no
  power wire is stripped (#126); if a lead must be bared, it is a thin signal wire, which #126 allows.
- A broken wire reads as "pressed": the loop fails safe.

### Circuit B: cutting the 12 V after a delay (contact 2)

The cut must work whatever the firmware does (#128: "the 12 V is cut in hardware after a delay").

- **Recommended: a 12 V delay-off relay module** with screw terminals and contacts rated at least 20 A DC (the fuse is
  20 A since 2026-12-05, #172; 15 A before), placed between the fuse and the 1-to-4 split harness. **Contact 2** drives its trigger input: when
  the button opens, the module counts its delay and then opens the 12 V to all servos.
  - Many cheap modules only reach 10 A or quote optimistic ratings; the one chosen must show its relay's DC contact
    rating on the relay itself.
  - The power wiring uses XT60 pigtails with pre-tinned ends into the module's screw terminals, so no power wire is
    stripped (#126). To be confirmed with the module bought; if its terminals need bare copper, choose another.
  - Mass: about 20 to 40 g for such modules (*guess*); to be weighed and added to the body model (#127).
- **Without new parts (fallback):** contact 2 is left unused, and "the second action" is the operator switching the
  power switch on the lid off. Then a crashed board would keep its servos powered until someone reaches the robot.

### The delay (decided 2026-12-03: about 12 s, and a second action cuts at once)

The damping lowers the robot to the floor in 10 to 12 s (PR #134). A cut before then drops the body from
part-way down; a cut after then leaves the servos powered for that long if a board has crashed.

| Delay | What happens on a normal stop | If a board has crashed |
|---|---|---|
| about 1 s | the body has hardly sunk; it falls the rest of the way (about 8 cm) | servos powered for 1 s |
| about 3 s | it has sunk part-way and falls the rest | 3 s |
| **about 12 s (recommended)** | the body has finished lying down softly; the cut changes nothing visible | 12 s |

Recommendation: about 12 s, because a crashed board holds its last goal (it does not keep walking: the servo moves
only to goals it is sent), so the longer delay costs little, and every normal stop ends soft. The modules' delays
are adjustable, so this is changed by a screwdriver, not by new parts.

**Maintainer's decision (2026-12-03, #129):** the 12 V is cut about 12 s after the button is pressed. A second action
cuts it at once: switching off the power switch on the lid, which is in series with the delay module's contacts, so
either one opens the 12 V.

**The power switch's place (coordinator's decision, 2026-12-05, #172):** the lid's power switch is in the **delay-off
module's supply line**, not in the 12 V power line. Switching it off removes the module's supply, so its relay opens
at once without counting the delay. The 12 V to the servos is cut only by the relay's 30 A contacts.
- The reason: the XT60 inline switch in the parts list is rated 15 A, too close to the trot's estimated 13.8 A peak
  (pre-order check, erg-private `docs/2026-12-05-order-list.md`, risk (e)).
- The switch now carries only the module's supply (tens of mA), so a small 12 mm panel-mount switch in the lid's
  12.5 mm hole is enough, wired with thin signal wire (#126).
- To check on the module bought: its relay opens at once when the module's own supply is removed.
- The fuse is 20 A: a 15 A fuse is usually run at 75–80 % of its rating, about the 13.8 A peak.

## 2. The operator's command path

### Path

```
phone browser ──Wi-Fi──┐
                       ├─► PC (command server) ──USB serial──► bridge board ──ESP-NOW broadcast──► 4 leg boards
PC keyboard ───────────┘
```

- **The PC runs one small command server** (Python): it serves the phone page over the home Wi-Fi, reads the PC's
  keyboard, and sends every command and the "alive" message to the bridge.
- **The bridge is a fifth ESP32 board** connected to the PC by USB. It forwards each message as an ESP-NOW broadcast
  on the channel the legs use, so all four legs receive each command at the same time and the legs never join the
  home Wi-Fi.
  - The other option, the legs joining the home Wi-Fi and the PC sending UDP, ties the legs' ESP-NOW channel to the
    router's channel and adds the router to the stop path. The bridge needs no new parts (a spare ESP32 board).
- Every message carries a sequence number; a leg acts on a command once.

### Messages

| Message | Sent | Effect on the legs (#128) |
|---|---|---|
| `alive` | every 0.1 s, from the server while the phone page or the keyboard window is open and connected | if none arrives for 0.3 s: damp |
| `stop` | the large button on the page, or the space bar | damp |
| `ready`, `stand`, `walk`, `stop walking`, `lie down`, `shutdown`, `reset` | page buttons or keys | the state changes in the safety states table of #128 |
| velocity command | the page's joystick or the arrow keys, while walking | the policy's command input |

- The server stops sending `alive` when the phone page has not answered for 0.3 s (the page sends its own `alive` to
  the server), so a phone that loses Wi-Fi also stops the robot.
- `stop` is sent three times, 20 ms apart, against a lost packet.
- **Velocity commands are ramped by the server** (maintainer's decision on #157, 2026-12-03): each value changes by at
  most about 0.15–0.2 m/s (or rad/s) per second, so that a jump from standing to full speed takes about 2 s. `stop` is
  never ramped.
- The worst case from a press on the phone to damping: the Wi-Fi to the PC, the USB serial, one ESP-NOW packet and
  one control period (20 ms). To be measured; the target is under 100 ms.

## What is checked where

- In simulation and CI (no hardware): the legs' reaction to the loop and to the messages, in Dyne's virtual network
  (PR #135 has the stop logic between the legs).
- On hardware (`hands-on`): the button's contacts and the loop on four boards; the module's delay and its cut under
  load; the time from a press on the phone to damping.

## Open points

1. The delay: about 12 s, decided by the maintainer on 2026-12-03 (#129); the power switch cuts at once, through the
   module's supply (#172).
2. The delay-off module: a candidate with its contact rating shown is chosen and added to the shopping list.
3. The button: chosen (IDEC XA, above); its collar is drawn in #122.
