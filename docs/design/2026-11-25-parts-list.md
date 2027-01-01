# Parts list for the first robot

Date: 2026-11-25, revised 2026-11-27, 2026-11-29 (#112, parts without solder) and 2026-12-19 (#112, the February order; no prices). Issues: #23, #31 (both stages bought together; parts to run the robot), #60
(12 V class servos and the redesign). Decided by the maintainer; this record was written with an AI assistant.

The list itself is [`hardware/bom.csv`](../../hardware/bom.csv), one row per part. It follows the robot design record
([2026-11-24-robot-and-comparison.md](2026-11-24-robot-and-comparison.md)). `tests/test_parts_list.py` checks that
its quantities match the MuJoCo model.

## Decided (2026-11-25)

| Point | Decision | Reason |
|---|---|---|
| Order of purchase | **Stage 1**: one leg plus spares (3 servos and 1 spare, 1 microcontroller, 1 IMU, 1 servo bus adapter, 1 foot switch and 1 spare). **Stage 2**: the other three legs. **Changed on 2026-11-25 (#31): both stages are bought together, within a few days** | First: the first hardware measurements need only one leg, and the choice of microcontroller may change if inference does not fit in the 20 ms control period. Changed because the maintainer aims to show the robot walking with learned split control in December 2026. The risk accepted: if inference does not fit on the XIAO ESP32S3, four boards may have to be replaced |
| IMU board | Adafruit LSM6DSOX (product 4438) | Same chip (LSM6DSOX) as Dyne's IMU record of 2026-11-21, so its analysis applies; I2C with a plug-in cable (STEMMA QT / Qwiic) |
| Servo bus interface | Waveshare Bus Servo Adapter (A), one per leg | The STS3215 sends and receives on one wire; this board already has the circuit that switches between the two, and passes the servo power through |
| Frame | Printed in PLA on a 3D printer available to the maintainer (Bambu Lab X2D); changed on 2026-11-25 from an outside printing service | The printer became available; only PLA is at hand. The frame is designed in #25 ([2026-11-25-first-leg-frame.md](2026-11-25-first-leg-frame.md)) |
| Where the list lives | In this public repository, with the parts and their sources. **Since 2026-12-19 without prices** (pena-meta decision of 2026-12-09: public text gives no prices or amounts) | Anyone can rebuild the robot from it. Prices are kept privately |
| Availability | Prefer parts that are unlikely to go out of stock; give a second source where one exists | Stock of the servo at one Japanese shop was seen both in stock and sold out on the same day |
| Power for stage 1 | A bench power supply with an adjustable current limit, set to 7.4 V: a 0-30 V, 0-10 A supply bought in Japan (any model with an adjustable current limit; for example OWON SPE3103) | The servo's stall current is not clear from the translated datasheet (both 650 mA and 2.5 A appear); the limit keeps the first runs safe, and the same supply measures the current needed to choose the battery. 10 A covers twelve servos at the larger stall current reading only with the current limit on; walking draws far less than stall |
| Power on the robot (#31) | Two-cell lithium-polymer battery, 7.4 V 2200 mAh, two packs (Gens Ace 60C, XT60), and a two-cell balance charger (G-FORCE G2, 0.8 A, about 3 h per pack) | Matches the servos' 7.4 V rating directly. Two packs let one charge while the other runs. The capacity is a first choice, to be checked against the current measured on the bench |
| Microcontroller supply (#31) | One Pololu D24V10F5 step-down regulator (5 V, 1 A, input 5.1-36 V) per leg | Works over the whole range of a two-cell battery (8.4 V full, about 6.4 V empty); 1 A leaves room for the radio's current peaks. Modules found in Japanese shops needed at least 7.5-8 V in, or gave only 300 mA |
| Foot switch (#31) | Omron SS-5GLD subminiature microswitch with lever | Small enough for the foot (the shank ends in a 12 mm sphere); the lever gives a light touch. The shop notes that delivery can be slow, so it is ordered first |

## Revised for the redesign (2026-11-27, #60)

The redesign ([2026-11-27-redesign.md](2026-11-27-redesign.md)) chose 12 V class servos and body L1; nothing is
ordered before this revision. The rows of the 2026-11-25 table above that name the STS3215, the 7.4 V supply, the
2-cell battery or its charger are replaced by these:

| Point | Revision | Reason |
|---|---|---|
| Servo | Waveshare ST3215, 12 V class (30 kg cm, 0.222 s per 60°, 6-12.6 V; Waveshare SKU 22414), 12 plus **2 spares** (1 before) | The redesign's choice. The seller's values are what the model uses (erg/design.py) and are checked on a real servo; one spare is for the bench identification of the servo, so that a broken one still leaves one spare |
| Second source of the servo | DFRobot ST3215 (SER0070) | Same name and rating; that it is the same servo is to be confirmed, as before |
| Battery | 3-cell lithium-polymer, 11.1 V 1300 mAh, two packs (G-FORCE Noir GFG910: 86 × 30 × 17 mm, 99 g), bought in Japan | 3 cells give 10.5-12.6 V between nearly empty and full, inside the servo's range and the servo bus adapter's labelled 9-12.6 V. The model's battery is an estimate of 120 g in a 35 × 75 × 25 mm box lying across the torso; this pack is lighter and fits the torso's inside width (about 98 mm), but is 86 mm long instead of 75 mm, so its box is checked in the torso's CAD. Bought in Japan because lithium batteries are hard to ship by air |
| Battery connector | The pack has a small (mini) connector; an adapter to XT60 is in the small parts | The robot's wiring keeps XT60 as before |
| Charger | G-FORCE G3 DUO (2-3 cells, two packs at once) | The 2-cell charger cannot charge 3-cell packs; two at once matches two packs |
| Bench power supply | Unchanged, set to 12 V with its current limit | It reaches 30 V |
| Microcontroller supply | Unchanged (Pololu D24V10F5, 5.1-36 V in) | Works over the 3-cell range |
| Servo bus adapter | Unchanged (Waveshare Bus Servo Adapter (A)) | Labelled for 9-12.6 V, the ST series' voltage |
| Push rods | A 4 × 3 mm carbon-fibre tube and two M2 ball links per leg (estimate, one lot per stage) | The knee is driven by a push rod in body L1. At the servo's stall torque the rod carries hundreds of newtons; a printed rod or a bare M2 threaded rod would buckle, so a tube is used with a longer crank (maintainer, 2026-11-27; #72) |
| Foot caps | Rubber or silicone caps over the 12 mm foot sphere (estimate), or printed in TPU | Grip and some impact absorption; which one follows the test print |
| Foot force sensors (optional, stage `option`) | Round force-sensitive resistors, 0.3-10 N (Alpha MF01A-N-221-A01), 4 plus 2 spares | The chosen tier lists foot force sensors; the foot switch already gives contact, so they are bought only if the maintainer decides to. **Not bought now (maintainer, 2026-11-27).** Not counted by the tests |

Ordering is planned for about 2026-12-01 (maintainer, 2026-11-27; Issue #69). The new rows were checked on 2026-11-27 (column `checked`); the rows kept from 2026-11-25 keep that date.

## Delivery times and domestic sources (2026-11-28, #110)

Added by an AI assistant from the sellers' public pages and search listings (no account, no order), to plan the order
of about 2026-12-01 to 12-03 (#69) against the goals for 2027-02-21 (#109): bench identification of the servo by
2026-12-14 (milestone M3) and the whole robot assembled by 2027-01-04 (M5). Delivery times are the sellers' own general
statements, not quotes for this order. Two Japanese shop pages could not be opened from the session that wrote this
(their sites were not reachable), so what is said about them comes from search listings and is **to be checked**.

| Part (rows of `hardware/bom.csv`) | Ships from | Delivery as stated | Could it delay M3 or M5? | Domestic alternative found |
|---|---|---|---|---|
| Waveshare ST3215 serial bus servo, 12 V (14) | China, Waveshare's own store | DHL 3-8 working days, FedEx 4-8, after up to 3 business days of processing ([shipping terms](https://www.waveshare.com/shipping)); the store's Q&A says 6-10 days by express ([Q&A](https://www.waveshare.com/shopping_q_a)) | **Yes, M3.** Ordered on 2026-12-01, arrival about 2026-12-07 to 12-16, so the bench identification by 12-14 is at risk at the late end | Sengoku Densho lists the same Waveshare item (SKU 22414) in Japan; Akizuki Denshi lists FEETECH's STS3215 12 V 30 kg cm (STS3215-C018), with low stock in the listing seen. The Waveshare ST3215 is commonly described as FEETECH's STS3215 under Waveshare's name; **that they are the same servo is to be confirmed**, as for DFRobot's |
| Second source: DFRobot ST3215 (SER0070) | China, DFRobot's store | DHL to Asia 2-5 business days; free DHL above a minimum order ([shipping](https://www.dfrobot.com/shipping)); processing time not stated | as above | — |
| Waveshare Bus Servo Adapter (A) (4) | China, Waveshare | as the servo | **Yes, M3**: the bench needs one adapter | none found; order with the servos |
| Omron SS-5GLD subminiature microswitch with lever (5) | Japan, RS Components | domestic; the shop notes that delivery can be slow (2026-11-25) | **Yes, M3 and M5**, if "slow" means weeks | order first, as decided on 2026-11-25 |
| Seeed Studio XIAO ESP32S3 (4) | Japan, Switch Science | domestic, a few days (not checked) | no | — (DigiKey: from the USA, about 3 days) |
| Adafruit LSM6DSOX (4) | USA, Adafruit; second source DigiKey (USA) | DigiKey: about 3 days to Japan by its own statement ([DigiKey Japan](https://www.digikey.jp/)); Adafruit direct not checked | no, if ordered from DigiKey; DigiKey's pages showed it in stock in some regions and not in others | no Japanese reseller found |
| Pololu D24V10F5 regulator (4) | USA, Pololu | Pololu lists RobotShop Japan and DigiKey Marketplace as its distributors for Japan ([distributors](https://www.pololu.com/product/2831/distributors)); times not checked | no, if ordered from a distributor in stock | RobotShop Japan |
| Bench power supply, batteries, charger, small parts, push rods, foot caps | Japan | domestic, a few days (not checked) | no | — |

Suggestions (for the maintainer's order, not decided):

1. **Order the servos and the servo bus adapters first**, on 2026-12-01, by express. They are the only parts that ship
   from abroad on the path to M3.
2. **For the bench, check the Japanese shops first.** If Sengoku Densho has the Waveshare ST3215 (SKU 22414) in stock,
   buying the 3 stage-1 servos and the spares there and the other 9 from Waveshare keeps M3 safe. Buying FEETECH's
   STS3215 instead (Akizuki) would need the sameness confirmed first, because the MuJoCo model uses the Waveshare
   listing's values; mixing makes the bench identification apply to one of the two only.
3. **IMU and regulators from DigiKey** (or RobotShop Japan for the regulators) rather than from the makers in the USA,
   for about 3 days' delivery.
4. **Foot switches first**, as decided on 2026-11-25, because the shop warns of slow delivery.
5. **Year-end and spares.** Japanese shops usually close for a few days around the new year, and Chinese sellers
   slow down around the Lunar New Year (early February 2027). A servo that fails after mid-December may take two
   weeks or more to replace, which is why the 2 spare servos matter for M5 and M7.

## Solder-free parts (2026-11-29, #112)

**Requirement (maintainer, 2026-11-28): keep soldering to a minimum.** Soldering takes the maintainer a long time
and risks bad joints, which would cost assembly time (milestone M5) and be hard to find on a walking robot. This
section replaces, for each place that needed soldering, the part or adds a ready-made cable. Researched by an AI
assistant from search listings only (no account, no order). **The shops' own pages could not be opened from the
session that wrote this** (Switch Science, Waveshare, RS and DigiKey were not reachable), so what is said about
them comes from search result summaries and is to be checked before ordering. Rows are in
`hardware/bom.csv`, whose new column `connection` says how each part connects without solder.

### Per place

| Place | Before | Now | Delivery | What changes |
|---|---|---|---|---|
| XIAO ESP32S3 pins | Loose pin headers (14 joints per board) | **Seeed XIAO ESP32S3 pre-soldered (102010634)**, [DigiKey](https://www.digikey.jp/en/products/detail/seeed-technology-co-ltd/102010634/26553885) | From the USA, about 3 days; DigiKey regional pages showed stock (59-80). No Japanese shop with the pre-soldered board was found (Switch Science lists the loose-header board) | Same board and pins; slightly heavier (headers). Firmware unchanged |
| 5 V for the microcontroller | Pololu D24V10F5, loose pins (3 joints per board) | **Hobbywing UBEC 3A (86010010)**: 5.5-26 V in, 5 V (or 6 V) at 3 A, 43 × 17 × 7 mm, 11 g, input leads and an output servo plug; [Sekido](https://sekido-rc.com/?pid=24946211) (sold out, no restock date, when seen) | Domestic if in stock; else from abroad (about 1-2 weeks, not checked). Not needed on the bench: the XIAO runs from USB there | **Set its jumper to 5 V** (6 V would exceed the XIAO's 5 V input). Input leads go into the bus adapter's screw terminal with the leg's feed; output plug to the XIAO's 5V pin and the ground hub with jumper wires. **About 9.5 g heavier per leg** than the Pololu board (see Mass below). Any 2-4 cell 5 V UBEC with leads works the same way |
| IMU to microcontroller | STEMMA QT on the IMU; wires on the XIAO side | **SparkFun Qwiic cable to four female jumper sockets, 150 mm**, [Switch Science 6895](https://www.switch-science.com/products/6895) (second source [Adafruit 4397](https://www.adafruit.com/products/4397)) | Domestic, a few days (one snapshot showed it sold out) | Black GND, red 3.3 V, blue SDA, yellow SCL: to the XIAO's GND (through the ground hub), 3V3, D4 (GPIO5) and D5 (GPIO6), the firmware's defaults |
| Battery, XT60 and power distribution | Wires soldered to XT60 | **XT60 male with 12 AWG leads** (robot input; [HobbyKing](https://hobbyking.com/en_us/xt60-male-w-12awg-silicon-wire-10cm-5pcs-bag.html)); **mini (airsoft-type) to XT60 adapter** for the pack ([HobbyKing](https://hobbyking.com/jp_jp/male-mini-tamiya-ar-drone-airsoft-to-female-xt60-3pcs-bag.html)); distribution with **WAGO 221-415 lever connectors** (one per pole), 18 AWG silicone wire to each leg | XT60 parts: no Japanese shop found in search listings, so from abroad (1-2 weeks, not checked), needed only at assembly. WAGO and wire: domestic | No DC plugs: the bus adapter's **screw terminal** takes the stripped feed (its 5.5 × 2.1 mm jack stays unused), so no XT60-to-DC cables are needed. The G-FORCE pack's connector is the airsoft "mini" type; both genders of the adapter are to be checked against the pack. Tool needed: a wire stripper |
| Main switch and fuse | None | **Inline mini blade fuse holder with leads** (car accessory, e.g. Amon; [Monotaro](https://www.monotaro.com/s/c-87825/)) with **15 A** and spare 10 A fuses. **Main switch: the battery's XT60 plug** (unplug to switch off). A ready-made XT60 inline switch was found only abroad ([Flyingtech](https://www.flyingtech.co.uk/product/xt60-on-off-power-switch), rating to check); listed as an option | Domestic for the fuse | Fuse value: walking draws a few amperes (to be measured on the bench); the seller's stall current is 2.7 A per servo, so 12 servos stalled at once would draw about 32 A, and getting up uses up to 0.9 of stall torque on several servos for well under a second. 15 A carries the short peaks of getting up (a blade fuse carries twice its rating for about a second or more) and blows on a short circuit or a long multi-servo stall, below the pack's 30C rating (39 A) and the XT60's rating. Change to 10 A if the bench shows the peaks stay below about 7 A. On the bench, the supply's current limit (set well below its 10 A) is the protection |
| Bench supply to the servo bus adapter | None | **4 mm banana plugs to female XT60 cable** (the robot's input is a male XT60, so the bench cable must end in a female one; the linked item is the male version) ([Progressive RC](https://progressiverc.com/products/male-xt60-to-male-banana-plug-power-adapter); [ToolkitRC TK40300](https://motionrc.com/products/toolkitrc-banana-plug-to-xt60-power-supply-cable-tk40300)), so the bench feeds the same input, fuse and distribution as the battery. **Until it arrives**: stripped 18 AWG wires from the supply's binding posts to the adapter's screw terminal (no part needed) | From abroad, not checked | No DC plug needed. A ready-made banana-to-5.5 × 2.1 mm cable at Switch Science (2149) is discontinued and was not rated for large currents |
| Foot switch | Omron SS-5GLD, solder terminals (2 joints per switch) | **Omron D2HW-C213M**: sealed (IP67) subminiature switch, hinge lever, normally open, **lead wires (AWG24) out of the bottom**, M3 screw mounting; [RS Japan 682-1907](https://jp.rs-online.com/web/p/micro-switches/6821907) (second source [DigiKey](https://www.digikey.jp/en/products/detail/omron-electronics-inc-emc-div/D2HW-C213M/1811911)) | RS showed limited stock; DigiKey from the USA, about 3 days | Each lead joins a jumper wire half in a WAGO 221-412 (or the ground hub). Firmware unchanged (normally open, to ground, pulled up). **Body size and lever position are to be checked against Omron's drawing before the foot is printed**: Omron states 78 % of the volume of its earlier sealed switch, and one listing gives 13.3 mm, close to the SS-5GLD's 12.8 mm; the foot's pocket (`erg/cad_leg.py`, `SWITCH_*`) and the 3 mm wire hole (two AWG24 leads, about 1.4 mm each) may need adjusting |
| Servo bus adapter to XIAO (UART) | Jumper wires | **Female jumper wires**: adapter TX/RX to the XIAO's D7 (GPIO44) and D6 (GPIO43), the firmware's defaults, and the adapter's GND to the ground hub; mode jumper in position A (UART) | — | Waveshare's own example connects a Raspberry Pi with jumper wires, so the UART header is expected to carry pins; **to be checked on the board** (the header's labels and whether TX goes to RX). Waveshare's wiki says "RX-RX, TX-TX" while Seeed's guide for its own adapter crosses them; the firmware's pins can be swapped in `menuconfig` |

**Per-leg wiring without solder.** The XIAO has one GND pin, and the IMU, the UBEC, the bus adapter's UART and
(if wired to ground) the foot switch all need it. A **WAGO 221-415 per leg** is the ground hub: jumper wires cut in
half, with the stripped end in the hub and the plug end on the XIAO's GND pin, the Qwiic cable's black socket, the
UBEC's plug and the adapter's GND pin. Jumper wires are about 26 AWG, at the lower limit of the WAGO 221
(0.14 mm² fine-stranded); fold the stripped end back once and check by pulling. The UBEC's input leads share the bus
adapter's screw terminal with the leg's feed (two wires in one clamp, to be checked on the board). Jumper wires on a
walking robot can work loose: a dab of hot glue or tape on each plug is planned.

### Remaining soldering

| With the parts above | Joints |
|---|---|
| XIAO, regulator, IMU cable, power wiring, fuse, bench cable, UART | **0** |
| Foot switch (D2HW-C213M with leads) | **0** |
| **Total** | **0** |

Fallbacks and what they would cost in joints:

- Foot switch back to the SS-5GLD (if the D2HW does not fit the foot or is out of stock): **8 joints** (4 switches
  × 2 terminals) plus 2 for a spare. Its quick-connect variant (SS-5GLT, 2.8 mm tabs) avoids solder with crimped
  receptacles, but the receptacles do not fit the foot's pocket without a redesign. Sensing contact from the servos'
  load readings instead of a switch is a further option, not decided.
- Pololu D24V10F5 kept instead of the UBEC: **12 joints** (4 boards × 3 used pins), and 9.5 g lighter per leg.
- XIAO with loose headers (if the pre-soldered board is out of stock): **56 joints** (4 boards × 14 pins).

### Mass (estimate; the model is not changed in #112)

The MuJoCo model is at 1.199 kg against the target of at most 1.2 kg (`erg/design.py`: `ELECTRONICS` 15 g per
leg, `WIRING` 40 g, `BATTERY` 120 g, all estimates). Estimates for the parts above, to be replaced by weighing them:

| Item | Model now | With the parts above (estimate) | Change |
|---|---|---|---|
| Per leg: XIAO pre-soldered with antenna (4 g), IMU (1.5 g), bus adapter (8 g), regulator | 15 g (Pololu about 1.5 g) | 24.5 g (UBEC 11 g, Hobbywing's figure) | +9.5 g per leg, **+38 g** |
| Wiring: battery adapter (6 g), XT60 input (7 g), fuse holder (10 g), WAGO connectors (6 × 3.5 g, 6 × 1.5 g), leg feeds (12 g), per-leg Qwiic cable and jumpers (4 × 4.5 g) | 40 g | about 83 g | **+43 g** |
| Battery: the chosen G-FORCE pack | 120 g | 99 g (seller's figure) | −21 g |
| **Total** | 1.199 kg | **about 1.26 kg** | **+60 g, over the 1.2 kg target** |

Most of the wiring difference is not caused by going solder-free: the 40 g estimate had little room for the signal
wires and the fuse that any build needs. The solder-free choices themselves add about 38 g (UBECs) and about 20 g
(WAGO connectors) against soldered joints. Because updating `erg/design.py` with these estimates would break the
mass target, the model is left as it is and the decision goes to the maintainer (draft issue in the pull request).
Ways back under 1.2 kg, not decided: one UBEC for all four XIAOs instead of one per leg (about −30 g; one supply
then feeds all four controllers, which changes the decision of one regulator per leg, #31), the Pololu boards
with 12 joints (−38 g against the UBECs), shorter wires and fewer WAGO hubs after the torso's layout is known, and weighing the real
parts first (the estimates above may be high or low by tens of grams).

Firmware: no pin changes (the defaults D0 foot switch, D4/D5 I2C, D6/D7 servo UART are kept). The model: unchanged
in #112, see above. The foot's CAD: to be checked against the D2HW's drawing.

Delivery risk (as in the #110 section): the
Omron D2HW-C213M sealed subminiature microswitch with hinge lever and lead wires
replaces the SS-5GLD and keeps its risk (RS's limited stock and slow delivery), so it is ordered first;
on the bench (M3) the foot switch is not needed. The other new parts are either domestic or not needed before the
assembly (M5); the bench needs only stripped wires from the supply's binding posts to the bus adapter, and USB for
the XIAO.

## The list for the February order (2026-12-19, #112)

Updated by an AI assistant from the final order list kept privately (erg-private,
`docs/2026-12-05-order-list.md`) and the decisions since 2026-11-29. `hardware/bom.csv` now follows that list.
Prices were removed from this record and from `hardware/bom.csv` on 2026-12-19, under the pena-meta decision of
2026-12-09 (public text gives no prices or amounts); earlier versions in the history are left as they are.

- **What is on hand:** the 14 servos, the 6 servo bus adapters and one leg's printed parts.
- **When the rest is bought:** in February 2027 (pena-meta decision of 2026-12-09); the date of the order is the
  maintainer's.
- **Printing:** the body's parts are printed by an online printing service in MJF nylon (PA12), for the stronger
  material. No plan waits for a printer at home (maintainer, 2026-12-18, #104).

What changed against the solder-free section above:

| Place | Before (2026-11-29) | Now | Why |
|---|---|---|---|
| Foot switch | Omron D2HW-C213M | **Omron D2GW-SC1L3M sealed microswitch with lever and lead wires** (1a, normally open; the normally closed SC1L2M is a different part) | It fits the foot's pocket in the printed leg (`erg/cad_leg.py`). **Delivery risk:** few in stock at the shops seen, and DigiKey listed a 26-week factory lead time when out of stock, so it is ordered first |
| 5 V for the microcontrollers | one Hobbywing UBEC per leg | **one iFlight PD100W Adapter** (XT60 in, USB out) and a USB-A to four USB-C power splitter | One supply instead of four (48 g against four UBECs of 11 g each); fewer parts to wire on each leg |
| Battery | G-FORCE Noir (mini connector) with a mini-to-XT60 adapter | **OVONIC 3S 1300 mAh 50C with XT60** (69 × 31 × 20 mm), two packs | It fits the torso's swappable battery bay (#136) and needs no adapter |
| Power distribution | WAGO 221-415 per pole and 18 AWG wire | **XT60 one-to-four harness and a Y cable**, XT60 pigtails with **pre-tinned ends** into the bus adapters' screw terminals | No stripping (#126). The WAGO 221-415 stays as each leg's ground hub |
| Fuse | 15 A blade fuse in a car holder with leads | **20 A, in a holder that plugs into XT60** | A ready-made one was not found; if none is found at the order, the coordinator is asked |
| Main switch | the battery's XT60 plug; an XT60 inline switch as an option | **a small lid switch** in the supply of the delay-off relay module | The XT60 switch found is rated to 15 A only (#172) |
| Stopping | none | **emergency stop button IDEC XA1E-BV3U02T-R** and a **delay-off relay module** (12 V, 30 A contacts, about 12 s) | The stop circuits of #129 and #145 |
| Knee push rod | carbon-fibre tube with M2 ball links | **igus KBRM-03 rod ends on an aluminium M3 round spacer, 40 mm** | A ready-made link of that length was not found; the spacer is stiff and needs no cutting (#126) |
| Knee | — | **F684ZZ flanged bearings** and 4 × 6 × 0.5 mm shims | The knee of the printed leg |
| Foot switch leads | WAGO 221-412 | **3M Scotchlok UR2** | Pressed with pliers, no stripping |

The test leg and the bench need only parts already on hand: the servos, a bus adapter, the printed leg, and power
from the bench supply (or batteries) through the adapter's screw terminal.

## What is still missing for the whole robot and its first walk (2027-01-01, #236)

Written by an AI assistant for an order in January: the maintainer wants to order within days, so that the robot can
be filmed walking at home before the results presentation of 2027-02-21. The list is what the equipment list
(erg-private `docs/2026-12-02-inventory.md`) and this record do **not** show as bought. What is on hand: the 14
servos, the 6 servo bus adapters and one leg's printed parts (FL). Prices, and the schedule from the order date, are
kept privately (erg-private, #236).

**None of the lead times below were confirmed on a shop's page.** The cloud session cannot open most shops' pages.
Each figure is a shop's general statement, a third party's figure, or an estimate, and its source is given. Every
row is to be checked at the order.

### The test leg on hand cannot be assembled yet

The leg on hand still needs, from this list: two rod ends (KBRM-03), one 40 mm link, two F684ZZ bearings, two shims,
the M4, M3 and M2 screws, the M2.5 washers and one foot switch. The one-leg check (M4a, #80) therefore also waits for
this order. The domestic rows bring it within about 3 days. Only the rod ends may come from abroad.

### Longest first

| # | Item | Quantity | Shop | Second source | Lead time to Japan (source) |
|---|---|---|---|---|---|
| 1 | **Printed body parts, MJF nylon PA12**: torso with its holders, lid, and the FR, HL and HR legs (`scripts/export_leg.py --all-legs`, #204, #206) | 1 set | JLC3DP | another MJF service (none checked) | **about 10-16 days** in all: file check and payment about 3 days (the test leg, 2026-12-03 to 12-06); build 72 h ([JLC3DP, PA12-HP](https://jlc3dp.com/jp/help/article/PA12-HP-Nylon)); shipping not stated (estimate 3-7 days). The assembly procedure's own estimate is 1-2 weeks (#119). The test leg's arrival date is not recorded, so this cannot be checked against it |
| 2 | **Delay-off relay module**, 12 V, 30 A DC contacts, about 12 s after the trigger drops (four checks in the erg-private order list) | 1 + 1 spare | eBay or Newegg listing (China or Hong Kong) | Del City "Time Delay on Release Relay" (USA) | **not stated**. Estimate 10-25 days for a parcel from China. Needed for the battery and the stop loop, **not for the first stand on the bench supply** |
| 3 | **XT60 one-to-four parallel harness**, 14 AWG or thicker | 1 + 1 spare | Zbotic (India) | domestic hobby shops or AliExpress (not checked) | not stated (estimate 10-20 days) |
| 4 | **iFlight PD100W Adapter** (5 V for the four microcontrollers, XT60 in) | 1 | iFlight's shop (China) | Rotorama (Czechia), Mantis FPV (Australia) | 2-3 business days of processing and 5-8 of express transit, for the USA ([a third party's guide](https://openelab.io/blogs/learn/does-iflight-ship-to-the-usa-shipping-tariffs-amp-delivery-explained)); not stated for Japan. On the bench the microcontrollers run from USB, so the first stand does not need it |
| 5 | **XT60 Y cable** (14 AWG), **XT60 male pigtails with pre-tinned ends** (14 AWG, 10 cm), **banana to XT60 bench cable** | 1 + 1, 5 + 1, 1 | ReadyMadeRC or GetFPV (USA); Flyingtech (UK) | ProgressiveRC (USA) | not stated (estimate 7-14 days). The bench cable is needed first (see "until it arrives" in the solder-free section) |
| 6 | **igus KBRM-03 rod ends** (M3 female, right-hand) | 8 + 2 spares | TME (Poland) | igus Japan; Rapid Online (UK, "despatched in 4 working days", [listing](https://www.rapidonline.com/igus-kbrm-03-swivel-head-3mm-bore-diameter-12-1426)) | not stated for TME (estimate 5-10 days). **Ask igus Japan first**: a domestic stock would make the test leg ready within days |
| 7 | **Omron D2GW-SC1L3M** foot switches (1a, leads) | 4 + 1 spare (1 is for the test leg) | DigiKey | Chip1Stop, RS | about 3 days from DigiKey ([DigiKey Japan](https://www.digikey.jp/)). **Stock is the risk**: one listing showed about 900 with a 14-week factory lead time if out ([Findchips](https://findchips.com/search/D2GW-SC1L3M%20BY%20OMR)), others 0-20; undated |
| 8 | **Seeed XIAO ESP32S3 pre-soldered (102010634)**, **Adafruit LSM6DSOX (4438)**, **IDEC XA1E-BV3U02T-R** stop button | 4, 4, 1 | DigiKey (one order) | Adafruit direct (IMU); Monotaro (button) | about 3 days ([DigiKey Japan](https://www.digikey.jp/)). Check that the button has 2.8 mm tabs, not solder terminals |
| 9 | **Bench items for the servo identification (#87)**: 12 V supply with a current limit, 5 A or more; a metal rod of 15-20 cm for the arm; a scale reading 1 g | 1 each | domestic | — | 1-3 days (estimate) |
| 10 | Domestic small parts: F684ZZ bearings (8 + 2), shims 4 × 6 × 0.5 (8 + 4), M3 female round spacers 40 mm × 6 mm (4 + 1), screws, nuts and M2.5 washers, tools | as in `hardware/bom.csv` | Misumi | Monotaro | 1-3 days (estimate) |
| 11 | OVONIC 3S 1300 mAh 50C XT60 batteries (2), G-FORCE G3 DUO charger | 2, 1 | Amazon.co.jp (OVONIC's shop); Joshin | ROCK-et | 1-3 days (estimate). Bought in Japan: lithium batteries are hard to ship by air |
| 12 | Qwiic cables (4), USB-A to four USB-C power splitter (1 + 1), WAGO 221-412 and 221-415, insulated 2.8 mm receptacles with a crimping tool, signal wire, lid switch (1 + 1), Scotchlok UR2, 20 A fuse and holder, foot caps | as in `hardware/bom.csv` | Switch Science; Monotaro; Misumi | Adafruit 4397 (cable) | 1-3 days (estimate). The fuse holder plugging into XT60 was not found ready-made (see the February list) |
| 13 | **Bridge board** between the PC and the legs' radio (the command path, #229 and #233) | 1 | **borrow**: dyne's equipment list has two unused XIAO ESP32C6 and two spare ESP32-DevKitC-VE (dyne-private inventory; ESP-NOW works between these chips) | a fifth XIAO ESP32S3 in the DigiKey order (row 8) | 0 days if borrowed. Borrowing needs dyne's agreement (the coordinator's) |

### Holidays

- **Japan's New Year:** many Japanese shops and carriers close for the first days of January, usually until about
  January 4 (each shop's notice; not checked). From an order on 01-05, the domestic lead times above apply as written.
- **Lunar New Year, 2027-02-06:** Chinese factories and shops slow down from late January to mid-February. This
  touches the printing service (JLC3DP), iFlight, the relay's seller and other Chinese sellers. Anything from China,
  **including a reprint of a broken part**, should be ordered before about **2027-01-25**. After that, a spare from
  China may not arrive before the film of 02-13/14. This is why the print order includes a spare leg.

### Does it fit together as on main

- **Body revision:** model revision 3 (`erg/design.py`, `MODEL_REVISION`). The print package was exported from main
  `3d7c867`, with the torso holding the 5 V converter and the relay (#207).
- **Connectors:** the battery and all power use XT60: female on the battery, male at the body's input, with the
  one-to-four harness to male pigtails. The pigtails' pre-tinned ends go into the servo bus adapters' screw terminals.
  The 5 V converter has an XT60 input. The microcontrollers take USB-C, and the IMU plugs in with Qwiic.
- **No soldering, drilling or gluing (#126):** every row above is chosen for this. Three rows still depend on what
  the shop's photo or datasheet shows:
  - the stop button's terminals (tabs);
  - the fuse holder's lead length for WAGO;
  - the relay module's screw terminals.

### To be confirmed by the maintainer's eye (photos or parts on arrival)

- The stop button's 2.8 mm tabs, and the delay-off relay's four points (the erg-private order list).
- The genders of every XT60 plug: female on the battery, male at the robot's input.
- The battery's JST-XH balance plug, and its mass (to weigh).
- That the rod ends are right-hand M3, and that the spacers' threads are at least 5 mm deep at both ends.
- The ten checks on the printed test leg (erg-private, `docs/2027-01-05-body-print-order.md`).

### What nobody has confirmed

- Every lead time above; the test print's arrival date, which is not in the equipment list.
- Stock: D2GW-SC1L3M, the delay-off relay (an unnamed listing), the PD100W, KBRM-03 in Japan, the Qwiic cable.
- The stop button's terminals: tabs or solder.
- That the delay-off relay opens at once when its own supply is switched off (the lid switch relies on it).
- The PD100W's low-voltage cut-off, and the genders of its XT60 plugs.
- A fuse holder that plugs into XT60; and whether the blade-fuse holder's leads are long enough for WAGO (11 mm).
- The battery's mass: 117 ± 20 g in one listing, 124 g in the model.
- That the 14 servos arrived and work: the functional check of #87 is not recorded as done.

## How to read `hardware/bom.csv`

- `stage`: 1 or 2, as above; `option` for parts not bought unless decided (not counted by the tests).
- `role`: what the part is for. The test counts `servo`, `microcontroller`, `imu`, `foot_switch`, `bus_adapter` and
  `regulator` against the model, and checks that `power_supply`, `battery` and `charger` are listed and that the
  battery's cell count suits the 12 V class servos. Since #112 also `cable`, `power_distribution` and `fuse` (wiring
  without solder; not counted), and `switch`. Since 2026-12-19 `regulator` is one 5 V supply for all four
  microcontrollers (not one per leg), and `printed_parts` lists the outsourced prints.
- `spare`: `yes` for spares, which the test does not count.
- The columns `reference_price`, `currency` and `tax_included` were removed on 2026-12-19 (pena-meta decision of
  2026-12-09: public text gives no prices). `checked` is the date the row's shop page or listing was last looked at.
- `second_source`: another shop or brand for the same part, where one is known. For the servo, DFRobot sells a 12 V
  servo named ST3215 with the same rating; **that it is the same servo is to be confirmed before buying it**, because
  the MuJoCo model uses the Waveshare listing's values.
- `ships_from`, `delivery`, `delivery_risk` (added 2026-11-28, #110): where the part ships from, the delivery time
  the seller states, and `yes` if that time could delay the bench identification (M3) or the assembly (M5); see the
  section above.
- `connection` (added 2026-11-29, #112): how the part connects without solder. A part that needs soldering says
  "needs soldering" and its number of joints; the test allows none among the per-leg electronic parts.
- `small_parts` rows (screws, tape, ties) are estimates without a shop. The servos come with horn screws
  and an accessory kit; M2 self-tapping screws for the frame are bought only if the kit has too few.

The bench power supply is bought in Japan (maintainer's choice, 2026-11-25).

## Not yet decided

- **Power wiring** on the robot (how the battery feeds four servo bus adapters and four regulators), designed with
  the torso frame. The parts and the scheme without solder are proposed in the solder-free section (#112); where
  they sit is designed with the torso frame.
- The mass budget was decided in #136: at most 1.33 kg without a head (`erg/body_targets.py`). The parts' masses
  are weighed when they arrive.
