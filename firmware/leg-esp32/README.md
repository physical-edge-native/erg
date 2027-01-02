# Leg firmware for the ESP32-S3 (stage 1: one leg on the bench)

Issue #54. Runs one leg of the erg robot on a Seeed Studio XIAO ESP32-S3: three Feetech STS3215 servos on their
serial bus (through a Waveshare Bus Servo Adapter (A)), an LSM6DSOX IMU on I2C and the foot microswitch on a GPIO.
Every 20 ms it reads the sensors, builds the leg's observation in the order of the training environment
(`erg/env.py`, including the leg's gait phase), runs the leg's base controller (`erg/base_controller.py`, #85:
phase coupling, velocity estimate with the rolling foot's term (#98), speed integral, foot placement, attitude,
inverse kinematics) and sends its three joint goals; then it advances the leg's gait clock by the controller's frequency correction. Every two periods
(25 Hz) it runs the policy in Dyne's `mlp-actor` (WebAssembly, interpreted by WAMR as in Dyne's own ESP32 firmware),
whose six outputs adjust the base controller (frequency, foot-placement residuals, step height, gains; #82). The
adjustments are ramped linearly from the previous policy step's over the two periods, as in training since #86
(#95; `POLICY_INTERPOLATE` in `obs_layout.h`, 0 to hold them instead). Without a policy the base controller walks alone. It sets the knee servo's torque limit from the knee angle
(#81). It prints the time of each stage and the loop's jitter.

**Needs the hardware** to run. Without hardware, CI checks that it builds with ESP-IDF (`.github/workflows/ci.yml`,
job "firmware") and the parts that do not touch the hardware are tested on the PC bit for bit against Python
(`tests/test_firmware_host.py`: servo packets, conversions, observation, gait clock, base gait, joint targets,
knee torque limit, and the base controller with the policy's adjustments over recorded walks with the neighbours'
messages). The trigonometry uses arithmetic-only functions (`main/xmath.c`, the same as `erg/exactmath.py` used in
training), so these are bit for bit the same as in training.

| File | What |
|---|---|
| `main/sts.c` | Servo bus packets (ping, read, write, sync write) and replies |
| `main/leg.c` | Sensor values to the observation; gait clock and base gait; policy output to servo goals |
| `main/base_ctrl.c` | The base controller of one leg and the policy's adjustments (as `erg/base_controller.py`) |
| `main/xmath.c` | Sine, cosine, arctangent, arccosine from correctly rounded operations only (as `erg/exactmath.py`) |
| `main/obs_layout.h` | Observation layout and the constants of the base gait, the base controller and the knee limit, generated from Python by `scripts/gen_firmware_layout.py` (a retune only regenerates it) |
| `main/policy.c` | Dyne's `mlp-actor` in WAMR |
| `main/main.c` | Drivers, the 20 ms loop, timing, the start-up bit check |

## Build and flash (ESP-IDF 5.5)

```bash
uv run python scripts/make_firmware_files.py                # optional: mlp-actor, a policy and the check file
cd firmware/leg-esp32
idf.py set-target esp32s3
idf.py menuconfig                                           # "erg leg": pins, servo ids, leg index, calibration
idf.py build flash monitor
```

`make_firmware_files.py` without `--agent` embeds an untrained policy of the trained one's shape, enough to measure
time and check bits; with `--agent runs/.../agent.pt` it embeds a trained per-leg actor that adjusts the base
controller (`scripts/train.py --form split`, the default action "base"). Enable
"Embed Dyne's mlp-actor, the policy and the check file" in menuconfig to use them.

At start the firmware prints `check: bit-exact` if the policy's outputs on the ESP32-S3 equal those of Dyne's
`mlp-actor` on the PC for the same observations, and the policy's time per evaluation.

## Settings kept out of the repository

Pins, servo ids, the leg index and the calibration (servo position at joint angle 0 and direction of each joint)
are set in `menuconfig` and kept in the device's `sdkconfig`, which is not committed. This stage uses no Wi-Fi; no
network settings, keys or device addresses belong in the repository.

## Not yet done

- Messages between legs (ESP-NOW): a later issue. Until then the base controller hears no neighbour; its message
  values (velocity estimate and speed integral) are computed and kept for sending.
- The IMU's mounting (`s_mount` in `main.c`) is identity until the board's orientation on the torso is fixed.
- Register addresses and the sign conventions of the servo's speed and load are from Feetech's memory table, to be
  checked on a real servo.

## The command path (Issue #238) — not yet run on a board

With `CONFIG_ERG_COMMANDS` on (menuconfig, "erg leg"), the leg follows the PC's command messages over ESP-NOW
(`docs/design/2026-12-23-command-and-telemetry-messages.md`), through the supervisor (`supervisor.c`, tested on the
PC bit for bit against `erg/supervisor.py`):

| State | What the servos do |
|---|---|
| off (at power-on) | torque off, whatever arrives, until a "ready" the stop logic allows |
| lying, lying down, damping, fault | soft hold: goal = present position, torque limit 25 % (erg/safety.py) |
| standing up | the ramp to the standing posture over `ERG_START_RAMP_MS`; then standing |
| standing | the standing posture |
| walking | the base controller (and the policy, if embedded) with the PC's velocity command |

It broadcasts `leg_state` every 0.1 s. Set the same `ERG_RADIO_CHANNEL` on every leg and on the PC's bridge board.
`ERG_BUTTON_GPIO` is the body button's loop (to ground; open = pressed), or -1 if it is not wired.
`ERG_STANDING_MODE` (off by default, Issue #267) adds erg.base_controller's standing mode while walking: with a
command of about zero, each leg holds its joint targets once its foot is on the ground in its stance and stops its gait
clock, and a nonzero command starts it again (`bc_step_stand`, tested on the PC bit for bit against Python). Not run
on a board.
`ERG_YAW_INTEGRAL_MILLI` (0 = off by default; 500 is the value adopted in simulation, Issue #269) adds
erg.base_controller's integral of the turning-speed error on the leg's own gyroscope (#264). With it:

- the controller sees the yaw rate less the offset measured while standing;
- the integral runs only once at least 1 s of that offset is measured, and while the IMU answers;
- it is kept over a stop and a new start, and starts from zero after the leg was off, lying, damped or faulted.

It is tested on the PC bit for bit against Python's reference records (`scripts/yaw_vectors.py`). Not run on a board.

The gyroscope's offset matters here. An offset left in the reading becomes a turn of the same size. In the simulation
of #264, offset differences between the legs of about ±0.2 degrees per second keep the joint targets within 1.2 times
today's roughness. The gyroscope's data sheet says (LSM6DSOX, STMicroelectronics data sheet DS12814):

- zero-rate level: ±1 dps (degrees per second), typical, at 25 °C. This value comes from a web search's excerpt of
  the data sheet; the PDF itself could not be opened from the session that wrote this.
- its change with temperature: about ±0.01 dps/°C. This is from a post on ST's community forum quoting the data sheet,
  and is not checked against the data sheet.

So the offset is measured while standing and subtracted, and 10 °C of warm-up after that measurement could leave
about 0.1 dps. The legs' real offsets, cold and warm, are a hands-on measurement (#271).

**Limits of this first version** (each a later issue):
- **Built in CI, never run on a board.**
- No leg-to-leg messages in Dyne's wire format yet, so no neighbour conditions. A stop still passes from leg to leg
  through `leg_state` (#246): a leg that hears another leg report damping or fault damps within about 0.1-0.2 s.
- The leg's own guard (Issue #242, `guard.c`, numbers from the model, **to be checked on the bench**): every goal of
  standing up, standing and walking is clamped to the range the motions use plus a margin (`erg/leg_guard.py`),
  where nothing touches the torso in the model; a servo reading 90 % load while moving slower than about 0.1 rad/s
  for 0.5 s damps the leg (reason 12). The servos' voltage and temperature are read with the position: below
  10.5 V for 0.2 s, or above 65 °C, the leg damps.
- Not yet fed to the supervisor: a servo not answering (fault), tilt, the policy's output.
- Standing up is a ramp from the present posture, not the righting sequence of `erg/righting.py`; start it lying
  on the belly.
- There is no bridge firmware for the PC side yet.
