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

### The button

A 22 mm panel-mount, latching mushroom emergency stop button with **two normally closed (NC) contacts** and
**screw terminals**: pressing latches it open; it is released by turning the head.

- Candidate: IDEC XW1E-BV402M-R (40 mm mushroom, 2 NC, push-lock turn-reset) or another of the IDEC XW1E 2 NC
  models. Some listings describe solder terminals for some XW1E variants: **check that the one bought has screw
  terminals** (no soldering, #112).
- Its 22 mm hole is already in the lid (#144, `ESTOP_HOLE` = 22.5 mm in `erg/cad_l1.py`). The head (40 mm across)
  is larger than the 30 mm guessed in `erg/torso_layout.py`; whether it still clears the thighs in the righting
  sequence is checked when the part is chosen (the clear region over the lid is 110 × 98 mm, 20 mm high).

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
  15 A), placed between the power switch and the 1-to-4 split harness. **Contact 2** drives its trigger input: when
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

1. The delay: about 12 s, decided by the maintainer on 2026-12-03 (#129); the power switch cuts at once.
2. The delay-off module: a candidate with its contact rating shown is chosen and added to the shopping list.
3. The button's head size against the thighs, once the part is chosen.
