# Voltage sag on the 12 V path, and what the 10.5 V stop reads

- Date: 2026-12-08
- Issues: #171 (stop below 10.5 V under load, merged), #172 (20 A fuse, merged)
- Status: research note. Written by the erg agent (an AI assistant). Only search results were read; the sources'
  pages were not opened from the cloud session. Nothing here is measured on erg's parts.

## Question

The pre-order check of 2026-12-05 (erg-private `docs/2026-12-05-order-list.md`, risk (a)) guessed the drop from the
battery to the servos as about 0.5 V at the trot's mean current (8.6 A) and about 1 V at its peak (13.8 A). It took
30–45 mΩ for the pack and 20–30 mΩ for the fuse, switch, relay and harness. How good is that guess, and what does the
10.5 V stop condition actually read?

## What the sources say

- **Pack resistance.**
  - One RC guide gives 1–4 mΩ per cell as typical for new packs at room temperature, rising with age and use
    ([RC Helicopter Fun](https://www.rchelicopterfun.com/lipo-internal-resistance.html); also
    [HobbyKing's guide](https://hobbyking.com/en_us/blog/lipo-internal-resistance-guide/)).
  - One 1300 mAh 3S pack listing (Turnigy Graphene, 75C) gives 13 mΩ for the whole pack
    ([HobbyKing](https://hobbyking.com/en_us/turnigy-graphene-1300mah-3s-75c-lipo-pack-w-xt60.html)).
  - No figure was found for the OVONIC 1300 mAh 3S 50C pack. A 50C pack of this size is likely somewhat higher than
    the 75C one (*guess*). Resistance also rises in the cold and as the pack ages.
- **Servo current.** Waveshare gives the 12 V ST3215's stall current as 2.7 A at 12 V and its no-load current as
  200 mA ([Waveshare docs](https://docs.waveshare.com/ST3215_Servo)). DFRobot's listing of the same servo gives 2.7 A
  and 180 mA ([DFRobot](https://www.dfrobot.com/product-2962.html)). A Feetech data sheet for a related model
  (ST-3215-C044) gives 3.2 A and 3.8 A under its test conditions, so 2.7 A should not be taken as an upper bound
  ([Feetech, via Akizuki](https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf)).

## Estimate of the path (all *guesses* except the pack figure above)

| Part | Resistance |
|---|---|
| Pack, new (13 mΩ listed for a 75C pack; up to about 25 mΩ for an older or 50C pack) | 13–25 mΩ |
| 4–5 XT60 contacts along the path (about 0.5–1 mΩ each) | 2–5 mΩ |
| 14 AWG leads, about 0.4 m out and back in total (8.3 mΩ/m) | about 3 mΩ |
| 20 A blade fuse and holder | 3–6 mΩ |
| Delay-off relay contacts (30 A automotive-type relay) | 2–5 mΩ |
| Split harness and pigtails to one leg | 2–4 mΩ |
| **Total** | **about 25–48 mΩ** |

Drop at the trot's currents:

| Current | Drop at 25 mΩ | Drop at 48 mΩ |
|---|---|---|
| mean 8.6 A | 0.22 V | 0.41 V |
| peak 13.8 A | 0.35 V | 0.66 V |
| 12 servos stalled at 2.7 A (32 A; the 20 A fuse opens after some time) | 0.81 V | 1.56 V |

- The guess of 2026-12-05 (about 0.5 V mean, 1 V peak) is on the safe side for the trot. The total-stall line shows
  why a stall must not last: the fuse is the limit there.

## What the 10.5 V stop reads

- The stop logic takes **the lowest supply voltage the leg's own servos report** (`erg/stop_logic.py`,
  `Received.voltage`). The ST3215's voltage register (`erg/sts.py`, `ADDR_PRESENT_VOLTAGE`, 0.1 V steps) is read at
  each servo's own supply input.
- So the sag of the pack, fuse, relay and harness is **already inside the reading**. This is the same quantity the
  simulation varied: the voltage at the servo, which sets its torque and speed.
- No allowance for the path is needed on top of 10.5 V. The limit is checked where it matters.
- The 0.2 s filter (10 periods) keeps the stop from tripping on the short dips of the trot's peaks (0.35–0.66 V
  above).
- The usual LiPo rule (stop near 3.5 V per cell under load) and this reading agree as long as the path drops less
  than about 0.5 V at the mean current, which the estimate above supports.

## What to measure on the bench (#87)

1. The pack's resistance on a charger that reports it, new and after a few weeks of use.
2. The voltage at one servo against the voltage at the pack, at a known current, to measure the path's drop.
3. The servo's stall current at 12 V and at 10.5 V, to see whether 2.7 A holds for erg's servos.

## Sources

- [RC Helicopter Fun, LiPo internal resistance](https://www.rchelicopterfun.com/lipo-internal-resistance.html)
- [HobbyKing, LiPo internal resistance guide](https://hobbyking.com/en_us/blog/lipo-internal-resistance-guide/)
- [HobbyKing, Turnigy Graphene 1300 mAh 3S 75C](https://hobbyking.com/en_us/turnigy-graphene-1300mah-3s-75c-lipo-pack-w-xt60.html)
- [Waveshare, ST3215 servo documentation](https://docs.waveshare.com/ST3215_Servo)
- [DFRobot, ST3215 12 V (product 2962)](https://www.dfrobot.com/product-2962.html)
- [Feetech ST-3215-C044 data sheet (Akizuki Denshi)](https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf)
